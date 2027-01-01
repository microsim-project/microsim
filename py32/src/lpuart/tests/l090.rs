//! Tests of the PY32L090's LPUARTs against the PY32L090 Reference Manual
//! (Chinese) V0.2 ("RM"). What they share with the PY32F032's is tested there.

use microsim_core::FindingKind;

use super::*;
use crate::pwr::l090::testing::{Asleep, DLPR, EXTI, PWR, RCC_BDCR, bench as asleep};
use crate::py32l090;
use crate::timer::tests::f040::alternate;

struct Lpuart {
    base: u32,
    /// Its bit in RCC_APBENR1, and the place of its clock in RCC_CCIPR: RM
    /// sections 6.4.15 and 6.4.17.
    enable: u32,
    select: u32,
    /// RM section 10.1.3.
    irq: u32,
    /// RM section 8.1.3.
    requests: [u32; 2],
    /// The pins of TX, RX, CTS and RTS with their alternate functions:
    /// PY32L090 Datasheet V1.4 tables 3-4 and 3-5.
    pins: [(&'static str, u32); 4],
}

const LPUARTS: [Lpuart; 2] = [
    Lpuart {
        base: 0x4000_8000,
        enable: 1 << 20,
        select: 11,
        irq: 29,
        requests: [0x0D, 0x0E],
        pins: [("PC5", 2), ("PC6", 3), ("PB11", 10), ("PB12", 10)],
    },
    Lpuart {
        base: 0x4000_9800,
        enable: 1 << 16,
        select: 13,
        irq: 30,
        requests: [0x32, 0x33],
        pins: [("PC7", 12), ("PC6", 12), ("PC10", 10), ("PC11", 10)],
    },
];

/// An LPUART on PCLK, with a driver outside on RX and one on CTS, both high.
fn wired_to(lpuart: &Lpuart) -> Wired {
    let mut b = Bench::with(Config::new(py32l090::device()), lpuart.base);
    b.or(0x4002_1034, 0xF).or(RCC_APBENR1, lpuart.enable);
    for (pin, af) in lpuart.pins {
        alternate(&mut b, pin, af);
    }
    let [tx, rx, cts, rts] = lpuart.pins.map(|(pin, _)| b.mcu.pad(pin).unwrap());
    let outside = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(outside, b.mcu.rails);
    let [sender, cts] =
        [rx, cts].map(|net| b.mcu.nets_mut().driver_add(net, outside, Electrical::PLACEHOLDER));
    b.mcu.drive(sender, Drive::High);
    b.mcu.drive(cts, Drive::High);
    Wired { bench: b, tx, rts, sender, cts }
}

/// RM section 32.4.
#[test]
fn each_lpuart_has_its_registers() {
    for lpuart in &LPUARTS {
        let mut w = wired_to(lpuart);
        for register in REGISTERS {
            assert_eq!(Some(w.bench.read(register.offset)), register.reset, "{}", register.name);
        }
    }
}

/// RM section 32.2.12: RTS is low while a frame can come, and data waits for
/// CTS. Section 10.1.3 has the interrupts.
#[test]
fn each_lpuart_sends_and_receives_and_controls_the_flow() {
    for lpuart in &LPUARTS {
        let mut w = wired_to(lpuart);
        w.bench.set(reg::BRR, BRR_4).set(reg::CR3, CTSE | RTSE);
        w.bench.set(reg::CR1, UE | TE | RE | RXNEIE);
        w.after(Time::from_us(50));
        assert_eq!(w.bench.mcu.nets().level(w.rts), Level::Low);
        w.bench.set(reg::TDR, 0x55);
        let start = w.now();
        w.send(0xA6, 8, start, Time::from_ns(500));
        w.after(Time::from_us(50));
        assert_eq!(w.changes(start), []);
        assert_eq!(w.bench.mcu.nets().level(w.rts), Level::High);
        assert!(w.bench.requests(lpuart.irq));
        assert_eq!(w.bench.read(reg::RDR), 0xA6);
        w.bench.mcu.drive(w.cts, Drive::Low);
        w.after(Time::from_us(50));
        assert_eq!(w.changes(start).len(), 10);
    }
}

/// RM section 32.2.11, with the requests of section 8.1.3.
#[test]
fn the_dma_serves_each_lpuart() {
    const DIR: u32 = 1 << 5;
    for lpuart in &LPUARTS {
        let [rx, tx] = lpuart.requests;
        let mut w = wired_to(lpuart);
        w.bench.or(0x4002_1038, 1).or(0x4002_1040, 1); // DMA, and SYSCFG
        for (address, value) in [
            (0x4001_0008, 0x3F3F << 16 | tx << 8 | rx), // SYSCFG_CFGR3: channels 1 and 2
            (0x2000_0100, 0x55),
            (0x4002_000C, 1), // DMA channel 1: one byte from LPUART_RDR
            (0x4002_0010, lpuart.base + reg::RDR),
            (0x4002_0014, 0x2000_0104),
            (0x4002_0008, 1),
            (0x4002_0020, 1), // channel 2: one byte to LPUART_TDR
            (0x4002_0024, lpuart.base + reg::TDR),
            (0x4002_0028, 0x2000_0100),
            (0x4002_001C, DIR),
            (0x4002_001C, DIR | 1),
        ] {
            w.bench.mcu.write(address, Size::Word, value).unwrap();
        }
        w.bench.set(reg::BRR, BRR_4).set(reg::CR3, DMAR | DMAT).set(reg::CR1, UE | TE | RE);
        let start = w.now() + Time::from_us(1);
        w.send(0xA6, 8, start, Time::from_ns(500));
        w.after(Time::from_us(50));
        assert_eq!(w.bench.mcu.read(0x2000_0104, Size::Byte), Ok(0xA6));
        assert_eq!(w.changes(start).len(), 10);
    }
}

/// A chip whose LPUART receives 9600 baud on the LSI, with RXNE's interrupt,
/// and a driver on RX.
fn sleeper(lpuart: &Lpuart) -> (Asleep, DriverId) {
    let mut b = asleep();
    let (rx, af) = lpuart.pins[1];
    let number: u32 = rx[2..].parse().unwrap();
    let port = 0x5000_0800; // GPIOC
    b.modify(port + 0x20, 0xF << (4 * number), af << (4 * number));
    b.modify(port, 0b11 << (2 * number), 0b10 << (2 * number));
    let net = b.mcu.pad(rx).unwrap();
    let part = b.mcu.sim.component_add("sender", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let sender = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(sender, Drive::High);
    b.modify(PWR, 0, 1 << 8).modify(RCC_BDCR, 0, 1 << 26); // DBP, and the LSI
    b.after(Time::from_ms(1));
    b.modify(RCC_CCIPR, 0, 0b10 << lpuart.select).modify(RCC_APBENR1, 0, lpuart.enable);
    b.set(lpuart.base + reg::BRR, BRR_9600);
    b.set(lpuart.base + reg::CR1, UE | UESM | RE | RXNEIE);
    b.after(Time::from_ms(1));
    (b, sender)
}

/// RM sections 32.2.13 and 5.3.2: with UESM an LPUART on the LSI wakes the
/// chip from each Stop mode, with the data of the frame. Section 10.2.4.3 has
/// the lines of EXTI, 24 and 25.
#[test]
fn a_frame_wakes_the_chip_from_every_stop_mode() {
    for lpuart in &LPUARTS {
        for (stop, regulator) in [(1, 0), (2, DLPR), (3, DLPR), (4, DLPR)] {
            let (mut b, sender) = sleeper(lpuart);
            b.cr1(0, 1 << 8 | stop | regulator).sleep();
            let start = b.mcu.now() + Time::from_ms(1);
            let levels = (0..8).map(|index| 0xA6 >> index & 1 != 0);
            for (index, high) in (0..).zip([false].into_iter().chain(levels).chain([true])) {
                let drive = if high { Drive::High } else { Drive::Low };
                let time = start + Time::from_ps(BAUD_9600.as_ps() * index);
                b.mcu.driver_schedule(sender, drive, time);
            }
            b.after(Time::from_us(1_900));
            assert_ne!(b.level("PB5"), Level::High, "Stop {stop}: it wakes with the stop bit");
            b.after(Time::from_us(300));
            assert_eq!(b.level("PB5"), Level::High, "Stop {stop}");
            assert_eq!(b.read(lpuart.base + reg::RDR), 0xA6, "Stop {stop}");
        }
    }
}

/// RM section 32.4.1, UESM: the clock has to be the LSI or the LSE. The line of
/// EXTI may not be masked.
#[test]
fn stop_mode_needs_a_low_speed_clock_and_the_line_of_exti() {
    for lpuart in &LPUARTS {
        let (mut b, _) = sleeper(lpuart);
        b.set(EXTI + 0x18, 1 << 1).set(EXTI + 0x1C, 0);
        b.cr1(0, 1 << 8 | 1);
        assert!(b.refused().contains("line of EXTI masked"));
        let (mut b, _) = sleeper(lpuart);
        b.set(lpuart.base + reg::CR1, 0).modify(RCC_APBENR1, lpuart.enable, 0);
        b.modify(RCC_CCIPR, 0b11 << lpuart.select, 0).modify(RCC_APBENR1, 0, lpuart.enable);
        b.set(lpuart.base + reg::CR1, UE | UESM | RE | RXNEIE).cr1(0, 1 << 8 | 1);
        assert!(b.refused().contains("PCLK or SYSCLK"));
    }
}

/// AN1112 V1.1 section 8: 5 cycles of the kernel clock between two writes of
/// LPUART_CR3. With the LSI, they are 1220.7 cycles of PCLK.
#[test]
fn writing_cr3_again_too_soon_is_a_finding() {
    for lpuart in &LPUARTS {
        for (lsi, cycles, expected) in
            [(false, 4, 1), (false, 6, 0), (true, 900, 1), (true, 1500, 0)]
        {
            let mut w = wired_to(lpuart);
            w.bench.mcu.sim.allow(FindingKind::Busy);
            if lsi {
                w.bench.mcu.write(RCC_APBENR1, Size::Word, PWREN).unwrap();
                w.bench.or(PWR, 1 << 8).or(RCC_BDCR, 1 << 26);
                let later = w.bench.mcu.cycles() + 4000;
                w.bench.at(later).or(RCC_CCIPR, 0b10 << lpuart.select);
                w.bench.or(RCC_APBENR1, lpuart.enable);
            }
            w.bench.set(reg::CR3, 1 << 14);
            let now = w.bench.mcu.cycles();
            w.bench.at(now + cycles).set(reg::CR3, 1 << 15 | 1 << 14);
            let findings = w.bench.mcu.sim.findings().len();
            assert_eq!(findings, expected, "{:#x}, LSI {lsi}, {cycles}", lpuart.base);
        }
    }
}
