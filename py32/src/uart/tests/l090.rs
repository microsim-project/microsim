//! Tests of the PY32L090's UARTs against the PY32L090 Reference Manual
//! (Chinese) V0.2 ("RM"). Both are on PC3 (TX) and PC4 (RX), UART1 in AF2 and
//! AF3 and UART2 in AF8 and AF9 (PY32L090 Datasheet V1.4 table 3-5). What they
//! share with the PY32F032's is tested there.

use super::*;
use crate::py32l090;
use crate::timer::tests::f040::alternate;

/// The base of a UART, its bit in RCC_APBENR1 and RCC_APBRSTR1, its interrupt
/// (RM section 10.1.3), its requests (section 8.1.3) and its alternate
/// functions.
type Uart = (u32, u32, u32, [u32; 2], [u32; 2]);

const UARTS: [Uart; 2] = [
    (0x4000_4800, 1 << 18, 29, [0x0B, 0x0C], [2, 3]),
    (0x4000_4C00, 1 << 19, 30, [0x39, 0x3A], [8, 9]),
];

fn wired_to((base, enable, _, _, af): Uart) -> Wired {
    let mut bench = Bench::with(Config::new(py32l090::device()), base)
        .enable(0x4002_1034, 0xF) // RCC_IOPENR
        .enable(APBENR1, enable);
    for (pad, af) in ["PC3", "PC4"].into_iter().zip(af) {
        alternate(&mut bench, pad, af);
    }
    let pads = ["PC3", "PC4"].map(|pad| bench.mcu.pad(pad).unwrap());
    let sender = sender(&mut bench, pads[1]);
    Wired { bench, pads, sender }
}

/// RM section 31.6, and sections 6.4.9 and 6.4.15 for the clock and the reset.
#[test]
fn each_uart_has_its_registers_its_clock_and_its_reset() {
    for uart in UARTS {
        let mut w = wired_to(uart);
        for register in REGISTERS {
            assert_eq!(Some(w.bench.read(register.offset)), register.reset, "{}", register.name);
        }
        w.bench.set(reg::CR1, 3);
        w.bench.mcu.write(APBRSTR1, Size::Word, uart.1).unwrap();
        w.bench.mcu.write(APBRSTR1, Size::Word, 0).unwrap();
        assert_eq!(w.bench.read(reg::CR1), 0);
        w.bench.mcu.write(APBENR1, Size::Word, 0).unwrap();
        assert!(w.bench.unreadable(reg::SR).contains("clock"));
    }
}

/// RM sections 31.4.1 and 31.4.2: a frame, with an address in its ninth bit.
/// Section 10.1.3 has the interrupts.
#[test]
fn each_uart_sends_and_receives_and_interrupts() {
    for uart in UARTS {
        let mut w = wired_to(uart);
        w.bench.at(100).set(reg::CR1, 3).set(reg::CR3, M_E).set(reg::CR2, RXNEIE).set(reg::BRR, 1);
        w.bench.at(200).set(reg::TAR, 0x55).set(reg::CR3, M_E | SEND_ADDR);
        w.send(200, levels("0 01100101 1 1"));
        w.bench.at(360);
        assert!(!w.bench.requests(uart.2));
        assert_eq!(w.sent(200, 11), "01010101011");
        assert!(w.bench.requests(uart.2));
        assert_eq!(w.sr() & (RXNE | ADDR_RCVD | ORE | FE | PE), RXNE | ADDR_RCVD);
        assert_eq!(w.bench.read(reg::DR), 0x1A6);
    }
}

/// RM section 31.6.4: SWAP exchanges the pins.
#[test]
fn swap_exchanges_the_pins() {
    let mut w = wired_to(UARTS[0]);
    w.bench.mcu.drive(w.sender, Drive::HighZ);
    w.bench.at(100).set(reg::CR1, 3 | SWAP).set(reg::BRR, 1);
    w.sender = sender(&mut w.bench, w.pads[0]);
    w.pads.reverse();
    w.bench.at(200).set(reg::DR, 0xA6);
    w.send(200, levels("0 01010101 1"));
    assert_eq!(w.sent(200, 10), "0011001011");
    assert_eq!(w.bench.read(reg::DR), 0xAA);
}

/// RM section 31.4.5, with the requests of section 8.1.3.
#[test]
fn the_dma_serves_each_uart() {
    const DIR: u32 = 1 << 5;
    for uart in UARTS {
        let [rx, tx] = uart.3;
        let mut w = wired_to(uart);
        w.bench.or(0x4002_1038, 1).or(0x4002_1040, 1); // DMA, and SYSCFG
        for (address, value) in [
            (0x4001_0008, 0x3F3F << 16 | tx << 8 | rx), // SYSCFG_CFGR3: channels 1 and 2
            (0x2000_0100, 0x55),
            (0x4002_000C, 1), // DMA channel 1: a byte from UART_DR
            (0x4002_0010, uart.0 + reg::DR),
            (0x4002_0014, 0x2000_0104),
            (0x4002_0008, 1),
            (0x4002_0020, 1), // channel 2: a byte to it
            (0x4002_0024, uart.0 + reg::DR),
            (0x4002_0028, 0x2000_0100),
            (0x4002_001C, DIR),
            (0x4002_001C, DIR | 1),
        ] {
            w.bench.mcu.write(address, Size::Word, value).unwrap();
        }
        w.bench.at(100).set(reg::CR1, 3).set(reg::BRR, 1);
        w.bench.at(200).set(reg::CR3, DMAR | DMAT);
        w.send(300, levels("0 01100101 1"));
        w.bench.at(700);
        assert_eq!(w.bench.mcu.read(0x2000_0104, Size::Byte), Ok(0xA6));
        let start = w.changes(200)[0].0;
        assert_eq!(w.sent(start, 10), "0101010101");
    }
}
