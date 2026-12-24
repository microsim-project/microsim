//! Tests of the PY32F040's USARTs against the PY32F040 Reference Manual V0.2
//! ("RM"), on a whole PY32F040.

use super::*;
use crate::testing;

const APBENR1: u32 = 0x4002_103C;
const APBENR2: u32 = 0x4002_1040;
const GPIOA: u32 = 0x5000_0000;

/// A USART and two pads of port A that it has: PY32F040 Datasheet V1.1 table
/// 3-3.
struct Usart {
    name: &'static str,
    base: u32,
    /// Its bit in an enable register of RCC.
    enable: (u32, u32),
    irq: u32,
    /// The numbers of the pads for TX and RX, and their alternate function.
    pads: [u32; 2],
    af: u32,
    /// The numbers of its requests to read and to write in SYSCFG_CFGR3.
    requests: [u32; 2],
}

const USART1: Usart = Usart {
    name: "USART1",
    base: 0x4001_3800,
    enable: (APBENR2, 14),
    irq: 27,
    pads: [9, 10],
    af: 1,
    requests: [7, 8],
};
const USART2: Usart = Usart {
    name: "USART2",
    base: 0x4000_4400,
    enable: (APBENR1, 17),
    irq: 28,
    pads: [2, 3],
    af: 1,
    requests: [9, 10],
};
const USART4: Usart = Usart {
    name: "USART4",
    base: 0x4000_4C00,
    enable: (APBENR1, 19),
    irq: 29,
    pads: [0, 1],
    af: 4,
    requests: [13, 14],
};

/// A PY32F040 that sleeps, with a USART on two pads and a sender on RX, which
/// it holds high.
struct Wired {
    bench: testing::Bench,
    tx: NetId,
    sender: DriverId,
    irq: u32,
}

/// Give pad `pad` of port A alternate function `af`.
fn route(bench: &mut testing::Bench, pad: u32, af: u32) {
    for (register, width, value) in [(0x20 + pad / 8 * 4, 4, af), (0x00, 2, 0b10)] {
        let shift = pad * width % 32;
        let old = bench.mcu.read(GPIOA + register, Size::Word).unwrap();
        let value = old & !(((1 << width) - 1) << shift) | value << shift;
        bench.mcu.write(GPIOA + register, Size::Word, value).unwrap();
    }
}

fn wired(usart: &Usart) -> Wired {
    let (register, bit) = usart.enable;
    let config = Config::new(crate::py32f040::device());
    let mut bench = testing::Bench::with(config, usart.base)
        .enable(0x4002_1034, 1) // RCC_IOPENR: GPIOA
        .enable(register, 1 << bit);
    for pad in usart.pads {
        route(&mut bench, pad, usart.af);
    }
    let mcu = &mut bench.mcu;
    let [tx, rx] = usart.pads.map(|pad| mcu.pad(&format!("PA{pad}")).unwrap());
    let outside = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(outside, mcu.rails);
    let sender = mcu.nets_mut().add_driver(rx, outside, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    Wired { bench, tx, sender, irq: usart.irq }
}

impl Wired {
    /// The sender drives RX with each of `levels` for a bit, from cycle
    /// `start`.
    fn send(&mut self, start: u64, levels: impl IntoIterator<Item = bool>) {
        for (cycle, high) in (start..).step_by(BIT as usize).zip(levels) {
            let time = self.bench.mcu.time_of_cycle(cycle);
            let drive = if high { Drive::High } else { Drive::Low };
            self.bench.mcu.schedule_drive(self.sender, drive, time);
        }
    }

    /// The changes on the net `net` from cycle `from`, in cycles.
    fn changes(&self, net: NetId, from: u64) -> Vec<(u64, Level)> {
        let clock = self.bench.mcu.chip.clock();
        let history = self.bench.mcu.nets().history(net).iter();
        history
            .map(|&(time, level)| (clock.edge_at_or_after(time), level))
            .filter(|&(cycle, _)| cycle >= from)
            .collect()
    }
}

/// The levels of a frame of 8 bits, with a stop bit.
fn levels(data: u8) -> Vec<bool> {
    let bits = (0..8).map(|index| data >> index & 1 != 0);
    [false].into_iter().chain(bits).chain([true]).collect()
}

/// RM section 30.3: the PY32F040's USARTs send and receive as the PY32F030's.
/// Section 12.1.3 has their interrupts, of which USART3 and USART4 share one.
#[test]
fn each_usart_sends_and_receives_and_interrupts() {
    // PA5 has USART3's TX and no pad of port A its RX, so USART3 has a test of
    // its own.
    for usart in [USART1, USART2, USART4] {
        let mut w = wired(&usart);
        w.bench.at(100).set(reg::BRR, 16).set(reg::CR1, UE | TE | RE | RXNEIE);
        w.bench.at(300).set(reg::DR, 0x55);
        w.send(300, levels(0xA6));
        w.bench.at(300 + 9 * BIT);
        assert!(!w.bench.requests(w.irq), "{}", usart.name);
        w.bench.at(300 + 10 * BIT + 4);
        assert!(w.bench.requests(w.irq), "{}", usart.name);
        assert_eq!(w.bench.read(reg::SR), TXE | TC | RXNE, "{}", usart.name);
        assert_eq!(w.bench.read(reg::DR), 0xA6, "{}", usart.name);
        assert_eq!(w.changes(w.tx, 300), frame(300, 0x55, 8), "{}", usart.name);
    }
}

/// RM section 12.1.3: position 29 is USART3's and USART4's.
#[test]
fn usart3_sends_and_has_usart4s_interrupt() {
    let config = Config::new(crate::py32f040::device());
    let mut bench =
        testing::Bench::with(config, 0x4000_4800).enable(0x4002_1034, 1).enable(APBENR1, 1 << 18);
    route(&mut bench, 5, 10);
    bench.at(100).set(reg::BRR, 16).set(reg::CR1, UE | TE);
    bench.at(300).set(reg::DR, 0x55).at(470);
    assert!(!bench.requests(29));
    bench.set(reg::CR1, UE | TE | TCIE).at(471);
    assert!(bench.requests(29));
    let clock = bench.mcu.chip.clock();
    let tx = bench.mcu.pad("PA5").unwrap();
    let history = bench.mcu.nets().history(tx).iter();
    let sent = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
    assert_eq!(sent.filter(|&(cycle, _)| cycle >= 300).collect::<Vec<_>>(), frame(300, 0x55, 8));
}

/// RM section 30.3.13, with the requests of section 10.1.3: a DMA channel
/// writes what TXE asks for, and another reads what RXNE has.
#[test]
fn the_dma_serves_each_usart() {
    for usart in [USART1, USART2, USART4] {
        let mut w = wired(&usart);
        let [rx, tx] = usart.requests;
        w.bench.or(0x4002_1038, 1); // RCC_AHBENR: DMA
        w.bench.or(APBENR2, 1); // SYSCFG
        let dr = usart.base + reg::DR;
        for (address, value) in [
            (0x4001_0008, rx | tx << 8), // SYSCFG_CFGR3: channels 1 and 2
            (0x2000_0100, 0x55),
            (0x4002_000C, 1), // DMA channel 1: one byte from USART_DR
            (0x4002_0010, dr),
            (0x4002_0014, 0x2000_0104),
            (0x4002_0008, 1),
            (0x4002_0020, 1), // channel 2: one byte to it
            (0x4002_0024, dr),
            (0x4002_0028, 0x2000_0100),
            (0x4002_001C, 1 << 4 | 1),
        ] {
            w.bench.mcu.write(address, Size::Word, value).unwrap();
        }
        w.bench.at(100).set(reg::BRR, 16).set(reg::CR3, DMAR | DMAT);
        w.bench.set(reg::CR1, UE | TE | RE);
        w.send(300, levels(0xA6));
        w.bench.at(500);
        assert_eq!(w.bench.mcu.read(0x2000_0104, Size::Byte), Ok(0xA6), "{}", usart.name);
        let sent: Vec<_> = w.changes(w.tx, 101);
        assert_eq!(sent, frame(sent[0].0, 0x55, 8), "{}", usart.name);
    }
}

// ---- LIN mode ----

/// USART1 in LIN mode with its receiver on, from cycle 100.
fn lin(cr2: u32) -> Wired {
    let mut w = wired(&USART1);
    w.bench.at(100).set(reg::BRR, 16).set(reg::CR2, LINEN | cr2).set(reg::CR1, UE | TE | RE);
    w
}

/// RM section 30.3.8.1: "13bit 0 will be sent as a break frame after setting
/// SBK. A "1" is then sent to allow detection of the next start bit."
#[test]
fn in_lin_mode_a_break_is_13_bits_of_low_and_one_of_high() {
    let mut w = lin(0);
    w.bench.at(300).set(reg::CR1, UE | TE | RE | SBK).set(reg::DR, 0x55).at(800);
    let mut expected = vec![(300, Level::Low), (300 + 13 * BIT, Level::High)];
    expected.extend(frame(300 + 14 * BIT, 0x55, 8));
    assert_eq!(w.changes(w.tx, 300), expected);
    assert_eq!(w.bench.read(reg::CR1), UE | TE | RE);
}

/// RM section 30.3.8.2, figures 30-9 and 30-10, and section 30.5.5, LBDL: LBD
/// is set after 10 or 11 bits of low "followed by a delimiter", for which the
/// detector waits as long as it takes. A shorter run sets nothing.
#[test]
fn lbd_is_set_at_the_end_of_10_or_11_bits_of_low() {
    for (lbdl, bits, is_break) in [
        (0, 9, false),
        (0, 10, true),
        (0, 25, true),
        (LBDL, 10, false),
        (LBDL, 11, true),
        (LBDL, 40, true),
    ] {
        let mut w = lin(lbdl);
        w.send(300, vec![false; bits]);
        let end = 300 + bits as u64 * BIT;
        w.send(end, [true]);
        w.bench.at(end - 1);
        assert_eq!(w.bench.read(reg::SR) & LBD, 0, "{bits} bits, LBDL {lbdl:#x}");
        w.bench.at(end + 2 * BIT);
        assert_eq!(w.bench.read(reg::SR) & LBD != 0, is_break, "{bits} bits, LBDL {lbdl:#x}");
    }
}

/// RM section 30.3.8.2: the detection "is completely independent of the USART
/// receiver". Figure 30-11: a break during data 1, of which the receiver makes
/// a character with a framing error, and data 2 after it is received.
#[test]
fn a_break_within_a_character_is_detected() {
    let mut w = lin(0);
    let data = [false, true, false, true].into_iter();
    w.send(300, data.chain([false; 13]).chain([true]).chain(levels(0xA6)));
    w.bench.at(300 + 10 * BIT);
    assert_eq!(w.bench.read(reg::SR) & (RXNE | FE | LBD), RXNE | FE);
    assert_eq!(w.bench.read(reg::DR), 0b101);
    // The run of low goes from bit 4 to bit 16.
    w.bench.at(300 + 17 * BIT + 1);
    assert_eq!(w.bench.read(reg::SR) & (RXNE | FE | LBD), LBD);
    w.bench.at(300 + 28 * BIT);
    assert_eq!(w.bench.read(reg::SR) & (RXNE | FE), RXNE);
    assert_eq!(w.bench.read(reg::DR), 0xA6);
}

/// RM section 30.5.5, LBDIE: "This controls the LBD in the USART_SR register".
/// Section 30.5.1, LBD: cleared by writing 0.
#[test]
fn lbd_requests_the_interrupt_with_lbdie_until_0_is_written() {
    let mut w = lin(0);
    w.send(300, vec![false; 13]);
    w.send(300 + 13 * BIT, [true]);
    w.bench.at(520);
    // Without the character that the receiver made of the break.
    w.bench.read(reg::DR);
    assert!(!w.bench.requests(w.irq));
    w.bench.set(reg::CR2, LINEN | LBDIE);
    assert!(w.bench.requests(w.irq));
    w.bench.set(reg::SR, !LBD);
    assert!(!w.bench.requests(w.irq));
    assert_eq!(w.bench.read(reg::SR) & LBD, 0);
}

/// RM section 30.3.8.2: "If LIN mode is not activated (LINEN=0) ... no
/// disconnect detection is performed", nor with the receiver off.
#[test]
fn a_break_sets_no_lbd_without_linen_or_re() {
    for (cr2, cr1) in [(0, UE | RE), (LINEN, UE | TE)] {
        let mut w = wired(&USART1);
        w.bench.at(100).set(reg::BRR, 16).set(reg::CR2, cr2).set(reg::CR1, cr1);
        w.send(300, vec![false; 13]);
        w.send(300 + 13 * BIT, [true]);
        w.bench.at(600);
        assert_eq!(w.bench.read(reg::SR) & LBD, 0);
    }
}

/// RM section 30.3.8: CLKEN, STOP and HDSEL "must remain bit 0", and section
/// 30.3.8.1 has "M=0".
#[test]
fn lin_mode_is_refused_with_the_settings_that_it_excludes() {
    for (offset, value) in [
        (reg::CR1, UE | TE | RE | M),
        (reg::CR2, LINEN | CLKEN),
        (reg::CR2, LINEN | STOP),
        (reg::CR3, HDSEL),
        (reg::CR3, ABREN),
    ] {
        let mut w = wired(&USART1);
        w.bench.at(100).set(reg::BRR, 16).set(reg::CR2, LINEN);
        if offset == reg::CR1 {
            assert!(w.bench.refused(offset, value).contains("LIN mode"));
        } else {
            let text = w.bench.set(offset, value).refused(reg::CR1, UE | TE | RE);
            assert!(text.contains("LIN mode"), "{text}");
        }
    }
}

// ---- IrDA mode ----

/// USART1 in IrDA mode at 64 cycles per bit, from cycle 100. Its idle frame
/// ends at 740.
fn irda(cr3: u32, psc: u32) -> Wired {
    let mut w = wired(&USART1);
    w.bench.at(100).set(reg::BRR, 64).set(reg::GTPR, psc).set(reg::CR3, IREN | cr3);
    w.bench.set(reg::CR1, UE | TE | RE);
    w
}

impl Wired {
    /// Pulses of low on RX, `width` cycles long, from each of `starts`.
    fn pulses(&mut self, starts: impl IntoIterator<Item = u64>, width: u64) {
        for start in starts {
            for (cycle, drive) in [(start, Drive::Low), (start + width, Drive::High)] {
                let time = self.bench.mcu.time_of_cycle(cycle);
                self.bench.mcu.schedule_drive(self.sender, drive, time);
            }
        }
    }
}

/// The starts of the bits that are 0 in a frame from cycle `start`.
fn zeros(start: u64, data: u8) -> Vec<u64> {
    let bits = levels(data).into_iter().zip((start..).step_by(64));
    bits.filter(|&(high, _)| !high).map(|(_, start)| start).collect()
}

/// RM section 30.3.12.1: a 0 is "a high pulse", 3/16 of a bit long, and "When
/// idle, the SIR output is in the low state". Section 30.3.12.2: with IRLP the
/// pulse is "3 times the low power baud rate", PSC cycles of PCLK.
///
/// Figure 30-19 has the pulse a quarter into the start bit, and closer to the
/// start of data bit 2.
#[test]
fn in_irda_mode_each_0_is_a_pulse() {
    for (cr3, psc, width) in [(0, 1, 12), (IRLP, 4, 12), (IRLP, 7, 21)] {
        let mut w = irda(cr3, psc);
        assert_eq!(w.bench.mcu.nets().level(w.tx), Level::Low);
        w.bench.at(800).set(reg::DR, 0x35).at(1500);
        let pulses = zeros(800, 0x35).into_iter().map(|bit| bit + 16);
        let expected: Vec<_> =
            pulses.flat_map(|at| [(at, Level::High), (at + width, Level::Low)]).collect();
        assert_eq!(w.changes(w.tx, 101), expected, "PSC {psc}");
        assert_eq!(w.bench.read(reg::SR) & TC, TC);
    }
}

/// RM section 30.3.12.1: "The SIR receive logic interprets the high state as a
/// '1' and the low pulse as a '0'", and figure 30-19.
#[test]
fn a_pulse_on_rx_is_received_as_a_0() {
    for data in [0x35, 0x00, 0xFF, 0xA6] {
        let mut w = irda(0, 1);
        w.pulses(zeros(1000, data), 12);
        w.bench.at(1000 + 10 * 64);
        assert_eq!(w.bench.read(reg::SR) & (RXNE | ERRORS), RXNE, "{data:#x}");
        assert_eq!(w.bench.read(reg::DR), u32::from(data));
        w.pulses(zeros(1640, !data), 12);
        w.bench.at(1640 + 10 * 64);
        assert_eq!(w.bench.read(reg::DR), u32::from(!data));
    }
}

/// RM section 30.3.12.1: "Pulses with a width of less than 1 PSC period must be
/// filtered out ... those with a width greater than 2 periods will be treated
/// as a valid pulse." In between they "may be received or filtered out", which
/// is a fault.
#[test]
fn a_short_pulse_is_filtered_out() {
    let start_bit = |width| {
        let mut w = irda(IRLP, 8);
        w.pulses([1000], width);
        let time = w.bench.mcu.time_of_cycle(1700);
        let stop = w.bench.mcu.advance_to(time);
        (stop, w)
    };
    let (_, mut w) = start_bit(7);
    assert_eq!(w.bench.read(reg::SR) & RXNE, 0);
    let (_, mut w) = start_bit(18);
    assert_eq!(w.bench.read(reg::SR) & RXNE, RXNE);
    let (stop, _) = start_bit(12);
    assert!(format!("{stop:?}").contains("IrDA pulse"), "{stop:?}");
}

/// RM section 30.3.12.1: "If the transmitter is busy ... any data on the IrDA
/// receive line will be ignored by the IrDA decoder."
#[test]
fn pulses_during_a_transmission_are_ignored() {
    let mut w = irda(0, 1);
    w.pulses(zeros(816, 0x35), 12);
    w.bench.at(800).set(reg::DR, 0x35).at(1600);
    assert_eq!(w.bench.read(reg::SR) & RXNE, 0);
}

/// The same section: "If the receiver is busy ... the data on the TX from the
/// USART to the IrDA will not be encoded".
#[test]
fn an_irda_transmission_during_a_reception_is_a_fault() {
    let mut w = irda(0, 1);
    w.pulses(zeros(1000, 0x35), 12);
    w.bench.at(1200).set(reg::DR, 0x35);
    let time = w.bench.mcu.time_of_cycle(1210);
    let stop = w.bench.mcu.advance_to(time).unwrap_err();
    assert!(format!("{stop:?}").contains("IrDA transmission"), "{stop:?}");
}

/// RM section 30.3.12: LINEN, STOP, CLKEN and HDSEL "must remain clear".
/// Section 30.5.7: PSC "can only be set to 00000001" in normal mode, and is not
/// 0 in low-power mode.
#[test]
fn irda_mode_is_refused_with_the_settings_that_it_excludes() {
    for (cr2, cr3, psc) in [
        (LINEN, 0, 1),
        (STOP, 0, 1),
        (CLKEN, 0, 1),
        (0, HDSEL, 1),
        (0, 0, 0),
        (0, 0, 2),
        (0, IRLP, 0),
    ] {
        let mut w = wired(&USART1);
        w.bench.at(100).set(reg::BRR, 64).set(reg::GTPR, psc);
        w.bench.set(reg::CR2, cr2).set(reg::CR3, IREN | cr3);
        let text = w.bench.refused(reg::CR1, UE | TE);
        assert!(text.contains("IREN"), "{text}");
    }
}

/// RM section 30.2: USART1 and USART2 support all functions. Those without a
/// model are refused by name.
#[test]
fn what_usart1_has_more_is_refused() {
    let mut w = wired(&USART1);
    for (offset, value, what) in [
        (reg::CR2, 1 << 12, "smartcard"),
        (reg::CR2, 1 << 7, "reserved"),
        (reg::CR3, 1 << 5, "smartcard"),
        (reg::CR3, 1 << 14, "ABRMOD"),
    ] {
        let text = w.bench.refused(offset, value);
        assert!(text.contains("USART1") && text.contains(what), "{text}");
    }
}

/// RM section 30.2: USART3 and USART4 do "not support lin, scen, irda".
#[test]
fn usart4_has_no_more_modes_than_the_py32f030s() {
    let mut w = wired(&USART4);
    for (offset, bit) in [(reg::CR2, 14), (reg::CR2, 12), (reg::CR3, 5), (reg::CR3, 1)] {
        let text = w.bench.refused(offset, 1 << bit);
        assert!(text.contains("USART4") && text.contains("reserved"), "{text}");
    }
    assert!(w.bench.refused(reg::GTPR, 1).contains("GTPR"));
}
