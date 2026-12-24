//! Tests of the PY32F040's USARTs against the PY32F040 Reference Manual V0.2
//! ("RM"), on a whole PY32F040.

use super::*;
use crate::testing;

const APBENR1: u32 = 0x4002_103C;
const APBENR2: u32 = 0x4002_1040;
const GPIOA: u32 = 0x5000_0000;
const GTPR: u32 = 0x18;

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

/// RM section 30.2: USART1 and USART2 support all functions. Those without a
/// model are refused by name.
#[test]
fn what_usart1_has_more_is_refused() {
    let mut w = wired(&USART1);
    for (offset, value, what) in [
        (reg::CR2, 1 << 14, "LIN"),
        (reg::CR2, 1 << 6, "LIN"),
        (reg::CR2, 1 << 12, "smartcard"),
        (reg::CR2, 1 << 7, "reserved"),
        (reg::CR3, 1 << 5, "smartcard"),
        (reg::CR3, 1 << 1, "IrDA"),
        (reg::CR3, 1 << 14, "ABRMOD"),
        (GTPR, 1, "GTPR"),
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
}
