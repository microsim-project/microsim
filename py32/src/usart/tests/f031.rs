//! Tests of the PY32F031's USARTs against the PY32F031 Reference Manual V0.6
//! ("RM"), on a whole PY32F031. What they share with the PY32F030's is tested
//! there, and LIN mode with the PY32F040's.

use super::f040::{Usart, Wired, dma_check, levels, wired_on};
use super::*;
use crate::py32f031;

const APBENR1: u32 = 0x4002_103C;
const APBENR2: u32 = 0x4002_1040;

/// The pads are those of PY32F031 Datasheet V1.1 table 3-3, the interrupts
/// those of RM section 12.1.3, and the requests those of section 10.1.3.
const USART1: Usart = Usart {
    name: "USART1",
    base: 0x4001_3800,
    enable: (APBENR2, 14),
    irq: 27,
    pads: [9, 10],
    af: 1,
    requests: [6, 5],
};
const USART2: Usart = Usart {
    name: "USART2",
    base: 0x4000_4400,
    enable: (APBENR1, 17),
    irq: 28,
    pads: [2, 3],
    af: 4,
    requests: [8, 7],
};
const USART3: Usart = Usart {
    name: "USART3",
    base: 0x4000_4800,
    enable: (APBENR1, 18),
    irq: 29,
    pads: [4, 1],
    af: 8,
    requests: [29, 28],
};

fn wired(usart: &Usart) -> Wired {
    wired_on(py32f031::device(), usart)
}

/// RM section 28.3: the three USARTs send and receive as the PY32F030's.
#[test]
fn each_usart_sends_and_receives_and_interrupts() {
    for usart in [USART1, USART2, USART3] {
        let mut w = wired(&usart);
        w.bench.at(100).set(reg::BRR, 16).set(reg::CR1, UE | TE | RE | RXNEIE);
        w.bench.at(300).set(reg::DR, 0x55);
        w.send(300, levels(0xA6));
        w.bench.at(300 + 9 * BIT);
        assert!(!w.bench.requests(w.irq), "{}", usart.name);
        w.bench.at(300 + 10 * BIT + 4);
        assert!(w.bench.requests(w.irq), "{}", usart.name);
        assert_eq!(w.bench.read(reg::DR), 0xA6, "{}", usart.name);
        assert_eq!(w.changes(w.tx, 300), frame(300, 0x55, 8), "{}", usart.name);
    }
}

/// RM section 28.3.10, with the requests of section 10.1.3.
#[test]
fn the_dma_serves_each_usart() {
    for usart in [USART1, USART2, USART3] {
        dma_check(wired(&usart), &usart, 1 << 4);
    }
}

/// RM chapter 28: "USART1 supports LIN". Section 28.5.5, LINEN: "In LIN mode,
/// LIN synchronization breaks (13 low bits) are sent by enabling the SBK bit",
/// and LBDL gives the bits of low that LBD needs, 10 or 11.
#[test]
fn usart1_has_lin_mode() {
    let mut w = wired(&USART1);
    w.bench.at(100).set(reg::BRR, 16).set(reg::CR2, LINEN | LBDL | LBDIE);
    w.bench.set(reg::CR1, UE | TE | RE).at(300).set(reg::CR1, UE | TE | RE | SBK);
    for (start, bits) in [(300, 10), (600, 11)] {
        w.send(start, vec![false; bits]);
        w.send(start + bits as u64 * BIT, [true]);
        w.bench.at(start + 14 * BIT);
        assert_eq!(w.bench.read(reg::SR) & LBD != 0, bits == 11, "{bits} bits");
        assert_eq!(w.bench.requests(w.irq), bits == 11, "{bits} bits");
    }
    assert_eq!(w.changes(w.tx, 300), [(300, Level::Low), (300 + 13 * BIT, Level::High)]);
}

/// RM chapter 28: "USART2 and USART3 have exactly the same functions, and do
/// not support IrDA, LIN and SmartCard".
#[test]
fn usart2_and_usart3_have_no_lin_mode() {
    for usart in [USART2, USART3] {
        for bit in [LINEN, LBDIE, LBDL] {
            let text = wired(&usart).bench.refused(reg::CR2, bit);
            assert!(text.contains(usart.name) && text.contains("LIN mode"), "{text}");
        }
    }
}

/// RM sections 28.5.5 and 28.5.6: bit 12 of USART_CR2 "is fixed to 0", as there
/// are only 1 and 2 stop bits, and the bits of IrDA and smartcard mode are
/// reserved. The manual has no USART_GTPR.
#[test]
fn no_usart_has_the_other_modes() {
    for usart in [USART1, USART2, USART3] {
        let bits = [(reg::CR2, 4), (reg::CR2, 7), (reg::CR2, 12), (reg::CR2, 15)];
        let modes = [(reg::CR3, 1), (reg::CR3, 2), (reg::CR3, 4), (reg::CR3, 5), (reg::CR3, 15)];
        for (offset, bit) in bits.into_iter().chain(modes) {
            let text = wired(&usart).bench.refused(offset, 1 << bit);
            assert!(text.contains(usart.name) && text.contains("reserved"), "{text}");
        }
        assert!(wired(&usart).bench.refused(reg::GTPR, 1).contains(usart.name));
    }
}
