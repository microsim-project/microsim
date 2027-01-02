//! The UARTs. TRM 1.4 chapter 26.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_esp::esp32c3::Standalone;

use crate::chip::{Bus, assert_refuses, bench, chip, idle, iram, level, pll_set, wait};

const UART0: u32 = 0x6000_0000;
const UART1: u32 = 0x6001_0000;

const FIFO: u32 = 0x00;
const INT_RAW: u32 = 0x04;
const INT_ST: u32 = 0x08;
const INT_ENA: u32 = 0x0C;
const INT_CLR: u32 = 0x10;
const CLKDIV: u32 = 0x14;
const STATUS: u32 = 0x1C;
const CONF0: u32 = 0x20;
const CONF1: u32 = 0x24;
const TXBRK_CONF: u32 = 0x44;
const IDLE_CONF: u32 = 0x48;
const MEM_CONF: u32 = 0x60;
const FSM_STATUS: u32 = 0x6C;
const CLK_CONF: u32 = 0x78;
const ID: u32 = 0x80;

const RXFIFO_FULL: u32 = 1 << 0;
const TXFIFO_EMPTY: u32 = 1 << 1;
const PARITY_ERR: u32 = 1 << 2;
const FRM_ERR: u32 = 1 << 3;
const RXFIFO_OVF: u32 = 1 << 4;
const DSR_CHG: u32 = 1 << 5;
const CTS_CHG: u32 = 1 << 6;
const BRK_DET: u32 = 1 << 7;
const RXFIFO_TOUT: u32 = 1 << 8;
const GLITCH_DET: u32 = 1 << 11;
const TX_BRK_DONE: u32 = 1 << 12;
const TX_BRK_IDLE_DONE: u32 = 1 << 13;
const TX_DONE: u32 = 1 << 14;

/// CONF0 after a reset: 8 bits, no parity, one stop bit.
const CONF0_RESET: u32 = 0x1000_001C;
const SW_RTS: u32 = 1 << 6;
const SW_DTR: u32 = 1 << 7;
const TXD_BRK: u32 = 1 << 8;
const LOOPBACK: u32 = 1 << 14;
const TX_FLOW_EN: u32 = 1 << 15;
const RXFIFO_RST: u32 = 1 << 17;
const TXFIFO_RST: u32 = 1 << 18;
const RXD_INV: u32 = 1 << 19;
const TXD_INV: u32 = 1 << 22;
const ERR_WR_MASK: u32 = 1 << 26;

const CONF1_RESET: u32 = 0xC060;
const RX_FLOW_EN: u32 = 1 << 20;
const RX_TOUT_EN: u32 = 1 << 21;

const MEM_CONF_RESET: u32 = 0x000A_0012;

/// The clocks of CLK_CONF: XTAL_CLK, undivided.
const CLOCKS_ON: u32 = 1 << 22 | 1 << 24 | 1 << 25;
const XTAL: u32 = CLOCKS_ON | 3 << 20;

const SYSTEM: u32 = 0x600C_0000;
const PERIP_CLK_EN0: u32 = SYSTEM + 0x10;
const PERIP_RST_EN0: u32 = SYSTEM + 0x18;
const ENABLES: u32 = 0xF9C1_E06F;

const GPIO: u32 = 0x6000_4000;
const IO_MUX: u32 = 0x6000_9000;
const ENABLE_W1TS: u32 = GPIO + 0x24;

/// The length of a bit at 100 kBd.
const BIT: Time = Time::from_us(10);

/// Set a UART to 100 kBd, without time between two frames.
fn set_up(mcu: &mut Standalone, uart: u32) {
    mcu.set(uart + CLK_CONF, XTAL);
    mcu.set(uart + CLKDIV, 400);
    mcu.set(uart + IDLE_CONF, 0x100);
    mcu.set(uart + CONF0, CONF0_RESET | RXFIFO_RST);
    mcu.set(uart + CONF0, CONF0_RESET);
    mcu.set(uart + INT_CLR, u32::MAX);
}

/// A chip whose UART0 has 100 kBd.
fn uart0() -> Standalone {
    let mut mcu = idle();
    set_up(&mut mcu, UART0);
    mcu
}

/// Connect `pin` to the output signal `signal`, through the GPIO matrix.
fn output_connect(mcu: &mut Standalone, pin: u32, signal: u32) {
    mcu.set(IO_MUX + 4 + 4 * pin, 1 << 12 | 2 << 10 | 1 << 9);
    mcu.set(GPIO + 0x554 + 4 * pin, signal);
}

/// Connect the input signal `signal` to `pin`, or to what else `pin` selects.
fn input_connect(mcu: &mut Standalone, signal: u32, pin: u32) {
    mcu.set(GPIO + 0x154 + 4 * signal, 1 << 6 | pin);
}

/// The levels of `pad` from `from` on, each with its time since then in tenths
/// of a microsecond.
fn levels(mcu: &Standalone, pad: &str, from: Time) -> Vec<(u64, Level)> {
    let history = mcu.nets().history(mcu.pad(pad).unwrap());
    let after = history.iter().filter(|(time, _)| *time >= from);
    let tenths = |time: Time| ((time - from).as_ps() + 50_000) / 100_000;
    after.map(|&(time, level)| (tenths(time), level)).collect()
}

/// When `pad` became low from `from` on.
fn falls(mcu: &Standalone, pad: &str, from: Time) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad(pad).unwrap());
    let falls = history.iter().filter(|(time, level)| *time >= from && *level == Level::Low);
    falls.map(|&(time, _)| time).collect()
}

/// Have `driver` give its line the bits `frame`, each of `bit`, from 10 µs from
/// now on, and run until a bit after the end. The line is high then.
pub fn line_send(mcu: &mut Standalone, driver: DriverId, frame: &str, bit: Time) {
    let start = mcu.now() + Time::from_us(10);
    for (n, level) in (0..).zip(frame.chars().chain(['1'])) {
        let drive = if level == '1' { Drive::High } else { Drive::Low };
        mcu.driver_schedule(driver, drive, start + Time::from_ps(bit.as_ps() * n));
    }
    let bits = frame.len() as u64 + 1;
    mcu.advance_to(start + Time::from_ps(bit.as_ps() * bits)).unwrap();
}

/// The bits of `byte` in a frame without parity.
pub fn frame(byte: u8) -> String {
    let bits = (0..8).map(|n| if byte >> n & 1 != 0 { '1' } else { '0' });
    ['0'].into_iter().chain(bits).chain(['1']).collect()
}

/// Registers 26.2 to 26.33, and U0RXD, which has a pull-up after a reset (table
/// 5.12-1). CTS and DSR are 0 as long as no pin is assigned to them (table
/// 5.11-1).
#[test]
fn a_uart_is_idle_after_a_reset() {
    let mut mcu = idle();
    for (offset, value) in [
        (INT_RAW, TXFIFO_EMPTY),
        (INT_ST, 0),
        (INT_ENA, 0),
        (CLKDIV, 0x2B6),
        (0x18, 8),
        (STATUS, 0xE000_8000),
        (CONF0, CONF0_RESET),
        (CONF1, CONF1_RESET),
        (0x34, 0),
        (0x38, 0xF0),
        (0x3C, 0x26E0),
        (0x40, 0x2200),
        (TXBRK_CONF, 0xA),
        (IDLE_CONF, 0x4_0100),
        (0x4C, 0),
        (0x50, 0x901),
        (0x54, 0x901),
        (0x58, 0xB),
        (0x5C, 0x32B),
        (MEM_CONF, MEM_CONF_RESET),
        (FSM_STATUS, 0),
        (CLK_CONF, 0x0370_1000),
        (0x7C, 0x0200_8270),
        (ID, 0x4000_0500),
    ] {
        assert_eq!(mcu.get(UART0 + offset), value, "{offset:#X}");
    }
}

/// Section 26.4.4: a low start bit, the data with its lowest bit first, and a
/// high stop bit.
#[test]
fn a_byte_goes_out_on_u0txd() {
    let mut mcu = uart0();
    let from = mcu.now();
    mcu.set(UART0 + FIFO, 0x53);
    wait(&mut mcu, Time::from_us(120));
    let start = falls(&mcu, "GPIO21", from)[0];
    let expected = [
        (0, Level::Low),
        (100, Level::High),
        (300, Level::Low),
        (500, Level::High),
        (600, Level::Low),
        (700, Level::High),
        (800, Level::Low),
        (900, Level::High),
    ];
    assert_eq!(levels(&mcu, "GPIO21", start), expected);
}

/// Section 26.4.4, and fields BIT_NUM, PARITY_EN, PARITY and STOP_BIT_NUM of
/// register 26.9. The next frame shows how long one is.
#[test]
fn the_format_of_a_frame_follows_conf0() {
    for (bits, parity, stop, length) in
        [(0, 0, 1, 70), (1, 3, 1, 90), (2, 2, 2, 105), (3, 3, 3, 120)]
    {
        let mut mcu = uart0();
        mcu.set(UART0 + CONF0, 1 << 28 | stop << 4 | bits << 2 | parity);
        let from = mcu.now();
        // Only the start bit is low, as the parity bit is high for so many
        // ones.
        mcu.set(UART0 + FIFO, 0xFF);
        mcu.set(UART0 + FIFO, 0xFF);
        wait(&mut mcu, Time::from_us(300));
        let falls = falls(&mcu, "GPIO21", from);
        let lasted = (falls[1] - falls[0]).as_ps().div_ceil(1_000_000);
        assert_eq!((falls.len(), lasted), (2, length), "{bits} {parity} {stop}");
    }
}

/// Section 26.4.3.1: a divisor of CLKDIV + CLKDIV_FRAG / 16. Ten bits of 100.5
/// cycles of 25 ns are 25.125 µs.
#[test]
fn the_baud_rate_has_a_fraction() {
    let mut mcu = uart0();
    mcu.set(UART0 + CLKDIV, 8 << 20 | 100);
    let from = mcu.now();
    for _ in 0..41 {
        mcu.set(UART0 + FIFO, 0xFF);
    }
    wait(&mut mcu, Time::from_us(1100));
    let falls = falls(&mcu, "GPIO21", from);
    let error = (falls[40] - falls[0]).as_ps().abs_diff(Time::from_us(1005).as_ps());
    assert!(falls.len() == 41 && error <= 50_000, "{error} ps");
}

/// Section 26.4.1: APB_CLK, RC_FAST_CLK or XTAL_CLK, by a divider of
/// SCLK_DIV_NUM + 1. RC_FAST_CLK has a divider of 4 after a reset, by
/// FOSC_DIV_SEL of RTC_CNTL_CLK_CONF_REG.
#[test]
fn the_core_clock_has_three_sources_and_a_divider() {
    let mut mcu = uart0();
    // APB_CLK has 80 MHz with the PLL.
    pll_set(&mut mcu, 480);
    mcu.set(SYSTEM + 0x58, 1 << 10 | 1);
    for (select, divider, cycles_per_s) in
        [(3, 1, 40_000_000), (1, 1, 80_000_000), (2, 1, 4_375_000), (3, 4, 10_000_000)]
    {
        mcu.set(UART0 + CLK_CONF, CLOCKS_ON | select << 20 | (divider - 1) << 12);
        let from = mcu.now();
        mcu.set(UART0 + FIFO, 0);
        wait(&mut mcu, Time::from_ms(1));
        // The start bit and eight bits of data, of 400 cycles each.
        let low = levels(&mcu, "GPIO21", falls(&mcu, "GPIO21", from)[0])[1].0;
        let expected = 9 * 400 * 10_000_000 / cycles_per_s;
        assert!(low.abs_diff(expected) <= 1, "{select} {divider}: {low}, {expected}");
    }
}

/// Table 5.12-1: U0RXD is the function 0 of GPIO20.
#[test]
fn a_byte_comes_in_on_u0rxd() {
    let mut mcu = uart0();
    let rxd = bench(&mut mcu, "GPIO20");
    for byte in [0x53, 0xFF, 0x00] {
        line_send(&mut mcu, rxd, &frame(byte), BIT);
        assert_eq!(mcu.get(UART0 + STATUS) & 0x3FF, 1);
        assert_eq!(mcu.get(UART0 + FIFO), u32::from(byte));
        assert_eq!(mcu.get(UART0 + STATUS) & 0x3FF, 0);
    }
    assert_eq!(mcu.get(UART0 + INT_RAW) & (PARITY_ERR | FRM_ERR | BRK_DET | GLITCH_DET), 0);
}

/// Table 5.11-1: U1TXD_out and U1RXD_in have the number 9, and only go through
/// the GPIO matrix.
#[test]
fn uart1_reaches_any_pin_through_the_gpio_matrix() {
    let mut mcu = idle();
    output_connect(&mut mcu, 4, 9);
    mcu.set(IO_MUX + 4 + 4 * 5, 1 << 12 | 1 << 9);
    let rxd = bench(&mut mcu, "GPIO5");
    mcu.drive(rxd, Drive::High);
    input_connect(&mut mcu, 9, 5);
    wait(&mut mcu, BIT);
    set_up(&mut mcu, UART1);
    assert_eq!(level(&mcu, "GPIO4"), Level::High);
    let from = mcu.now();
    mcu.set(UART1 + FIFO, 0xFE);
    line_send(&mut mcu, rxd, &frame(0xA5), BIT);
    assert_eq!(mcu.get(UART1 + FIFO), 0xA5);
    let start = falls(&mcu, "GPIO4", from)[0];
    assert_eq!(levels(&mcu, "GPIO4", start), [(0, Level::Low), (200, Level::High)]);
}

/// Section 5.4.3: "When GPIO_FUNCy_IN_SEL is set to 0x1F, input signal is
/// always 0", 0x1E is always 1, and the input can be inverted. Table 5.11-1 has
/// the inputs of a UART at 0 if no pin is assigned to them.
#[test]
fn an_input_signal_can_be_constant() {
    let mut mcu = idle();
    let mut rxd = |select: u32| {
        mcu.set(GPIO + 0x154 + 4 * 9, select);
        mcu.get(UART1 + STATUS) >> 15 & 1
    };
    assert_eq!(rxd(0), 0);
    assert_eq!((rxd(1 << 6 | 0x1E), rxd(1 << 6 | 0x1F)), (1, 0));
    assert_eq!((rxd(1 << 6 | 1 << 5 | 0x1E), rxd(1 << 6 | 1 << 5 | 0x1F)), (0, 1));
    let what = "an input signal from a pin that the chip does not have";
    assert_refuses(mcu.try_set(GPIO + 0x154 + 4 * 9, 1 << 6 | 22), what);
}

/// Section 26.3: UART_TXD_INV and UART_RXD_INV.
#[test]
fn the_lines_can_be_inverted() {
    let mut mcu = uart0();
    let rxd = bench(&mut mcu, "GPIO20");
    mcu.drive(rxd, Drive::Low);
    mcu.set(UART0 + CONF0, CONF0_RESET | TXD_INV | RXD_INV);
    wait(&mut mcu, Time::from_us(200));
    mcu.set(UART0 + CONF0, CONF0_RESET | TXD_INV | RXD_INV | RXFIFO_RST);
    mcu.set(UART0 + CONF0, CONF0_RESET | TXD_INV | RXD_INV);
    assert_eq!(level(&mcu, "GPIO21"), Level::Low);
    let inverted: String =
        frame(0x53).chars().map(|bit| if bit == '0' { '1' } else { '0' }).collect();
    line_send(&mut mcu, rxd, &(inverted + "00"), BIT);
    assert_eq!(mcu.get(UART0 + FIFO), 0x53);
}

/// Section 26.4.2, and UART_TXFIFO_CNT of register 26.19.
#[test]
fn the_tx_fifo_holds_128_bytes() {
    let mut mcu = uart0();
    // The first goes to the line.
    for n in 0..129 {
        mcu.set(UART0 + FIFO, n);
        mcu.run(4).unwrap();
    }
    assert_eq!(mcu.get(UART0 + STATUS) >> 16 & 0x3FF, 128);
    assert_refuses(mcu.try_set(UART0 + FIFO, 0), "TX FIFO while it is full");

    let mut mcu = uart0();
    for n in 0..20 {
        mcu.set(UART0 + FIFO, n);
    }
    mcu.set(UART0 + CONF0, CONF0_RESET | TXFIFO_RST);
    assert_eq!(mcu.get(UART0 + STATUS) >> 16 & 0x3FF, 0);
}

/// Section 26.4.2: "When data stored in Tx_FIFO is less than
/// UART_TXFIFO_EMPTY_THRHD, a UART_TXFIFO_EMPTY_INT interrupt is generated".
#[test]
fn txfifo_empty_comes_below_its_threshold() {
    let mut mcu = uart0();
    mcu.set(UART0 + CONF1, 2 << 9 | 0x60);
    for _ in 0..4 {
        mcu.set(UART0 + FIFO, 0x55);
    }
    mcu.set(UART0 + INT_CLR, TXFIFO_EMPTY);
    // One byte is on the line, and three are in the FIFO.
    wait(&mut mcu, Time::from_us(190));
    assert_eq!(mcu.get(UART0 + INT_RAW) & TXFIFO_EMPTY, 0);
    wait(&mut mcu, Time::from_us(20));
    assert_eq!(mcu.get(UART0 + STATUS) >> 16 & 0x3FF, 1);
    assert_eq!(mcu.get(UART0 + INT_RAW) & TXFIFO_EMPTY, TXFIFO_EMPTY);
    // It lasts as long as its cause.
    mcu.set(UART0 + INT_CLR, TXFIFO_EMPTY);
    assert_eq!(mcu.get(UART0 + INT_RAW) & TXFIFO_EMPTY, TXFIFO_EMPTY);
}

/// Section 26.4.4: "If all data in Tx_FIFO has been sent, a UART_TX_DONE_INT
/// interrupt is generated".
#[test]
fn tx_done_comes_after_the_last_stop_bit() {
    let mut mcu = uart0();
    mcu.set(UART0 + FIFO, 0x55);
    mcu.set(UART0 + FIFO, 0x55);
    wait(&mut mcu, Time::from_us(199));
    assert_eq!((mcu.get(UART0 + INT_RAW) & TX_DONE, mcu.get(UART0 + FSM_STATUS)), (0, 1 << 4));
    wait(&mut mcu, Time::from_us(2));
    assert_eq!((mcu.get(UART0 + INT_RAW) & TX_DONE, mcu.get(UART0 + FSM_STATUS)), (TX_DONE, 0));
}

/// Section 26.4.4: "If the transmitter stays idle for UART_TX_IDLE_NUM or more
/// time, a UART_TX_BRK_IDLE_DONE_INT interrupt is generated". ESP-IDF's
/// `uart_set_tx_idle_num` has it as the "idle interval after tx FIFO is empty",
/// where the manual has "the minimum interval between data frames".
#[test]
fn tx_idle_num_keeps_the_line_idle_once_the_fifo_is_empty() {
    let mut mcu = uart0();
    mcu.set(UART0 + IDLE_CONF, 7 << 10 | 0x100);
    let from = mcu.now();
    mcu.set(UART0 + FIFO, 0xFF);
    mcu.set(UART0 + FIFO, 0xFF);
    wait(&mut mcu, Time::from_us(210));
    assert_eq!(mcu.get(UART0 + INT_RAW) & (TX_DONE | TX_BRK_IDLE_DONE), TX_DONE);
    mcu.set(UART0 + FIFO, 0xFF);
    wait(&mut mcu, Time::from_us(229));
    assert_eq!(mcu.get(UART0 + INT_RAW) & TX_BRK_IDLE_DONE, 0);
    wait(&mut mcu, Time::from_us(5));
    assert_eq!(mcu.get(UART0 + INT_RAW) & TX_BRK_IDLE_DONE, TX_BRK_IDLE_DONE);
    let start = falls(&mcu, "GPIO21", from)[0];
    let levels = levels(&mcu, "GPIO21", start);
    // Each start bit: that of the second byte right after the first, and that
    // of the third after seven bits.
    assert_eq!((levels[2], levels[4]), ((1000, Level::Low), (2700, Level::Low)));
}

/// Section 26.4.4: with UART_TXD_BRK the transmitter holds its line low once
/// the data is sent, here for TX_BRK_NUM bits, and UART_TX_BRK_DONE_INT
/// follows.
#[test]
fn a_break_follows_the_data() {
    let mut mcu = uart0();
    mcu.set(UART0 + TXBRK_CONF, 25);
    let from = mcu.now();
    mcu.set(UART0 + FIFO, 0xFF);
    mcu.set(UART0 + CONF0, CONF0_RESET | TXD_BRK);
    wait(&mut mcu, Time::from_us(345));
    assert_eq!(mcu.get(UART0 + INT_RAW) & TX_BRK_DONE, 0);
    wait(&mut mcu, Time::from_us(20));
    assert_eq!(mcu.get(UART0 + INT_RAW) & TX_BRK_DONE, TX_BRK_DONE);
    let start = falls(&mcu, "GPIO21", from)[0];
    let expected = [(0, Level::Low), (100, Level::High), (1000, Level::Low), (3500, Level::High)];
    assert_eq!(levels(&mcu, "GPIO21", start), expected);
}

/// Section 26.4.2 has the interrupt with more bytes than the threshold, and
/// esp-hal's `read_exact_async` relies on it with as many.
#[test]
fn rxfifo_full_comes_at_its_threshold() {
    let mut mcu = uart0();
    mcu.set(UART0 + CONF1, 2);
    let rxd = bench(&mut mcu, "GPIO20");
    line_send(&mut mcu, rxd, &frame(1), BIT);
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_FULL, 0);
    line_send(&mut mcu, rxd, &frame(2), BIT);
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_FULL, RXFIFO_FULL);
    mcu.set(UART0 + INT_CLR, RXFIFO_FULL);
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_FULL, RXFIFO_FULL);
    assert_eq!(mcu.get(UART0 + FIFO), 1);
    mcu.set(UART0 + INT_CLR, RXFIFO_FULL);
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_FULL, 0);
}

/// Section 26.4.2: "when Rx_FIFO receives more data than its capacity, a
/// UART_RXFIFO_OVF_INT interrupt is generated".
#[test]
fn the_rx_fifo_holds_128_bytes_and_loses_what_comes_after() {
    let mut mcu = uart0();
    let rxd = bench(&mut mcu, "GPIO20");
    for n in 0..128 {
        line_send(&mut mcu, rxd, &frame(n), BIT);
    }
    assert_eq!((mcu.get(UART0 + INT_RAW) & RXFIFO_OVF, mcu.get(UART0 + STATUS) & 0x3FF), (0, 128));
    line_send(&mut mcu, rxd, &frame(0xFF), BIT);
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_OVF, RXFIFO_OVF);
    for n in 0..128 {
        assert_eq!(mcu.get(UART0 + FIFO), n);
    }
    assert_refuses(mcu.try_get(UART0 + FIFO), "RX FIFO while it is empty");
}

/// Section 26.4.4: RXFIFO_TOUT comes "when the bus is in the idle state for
/// more than UART_RX_TOUT_THRHD bit time on current baud rate after the
/// receiver has received at least one byte".
#[test]
fn rxfifo_tout_comes_once_the_line_has_been_idle() {
    let mut mcu = uart0();
    mcu.set(UART0 + MEM_CONF, MEM_CONF_RESET & 0xFFFF | 20 << 16);
    mcu.set(UART0 + CONF1, CONF1_RESET | RX_TOUT_EN);
    let rxd = bench(&mut mcu, "GPIO20");
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_TOUT, 0);
    // The stop bit is taken 15 µs before the end of this.
    line_send(&mut mcu, rxd, &frame(0x42), BIT);
    wait(&mut mcu, Time::from_us(180));
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_TOUT, 0);
    wait(&mut mcu, Time::from_us(10));
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_TOUT, RXFIFO_TOUT);
    // ESP-IDF's driver leaves a byte in the FIFO to have it come.
    mcu.set(UART0 + INT_CLR, RXFIFO_TOUT);
    line_send(&mut mcu, rxd, &frame(0x43), BIT);
    for _ in 0..2 {
        mcu.get(UART0 + FIFO);
    }
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.get(UART0 + INT_RAW) & RXFIFO_TOUT, 0);
}

/// Section 26.4.4: a wrong parity bit and a missing stop bit have an interrupt
/// each, and the data is still stored. UART_ERR_WR_MASK of register 26.9: "The
/// receiver stops storing data into FIFO when data is wrong".
#[test]
fn a_wrong_frame_is_stored_unless_err_wr_mask_is_set() {
    for (mask, stored) in [(0, 1), (ERR_WR_MASK, 0)] {
        let mut mcu = uart0();
        let rxd = bench(&mut mcu, "GPIO20");
        // Even parity, of 0x53, with four ones.
        mcu.set(UART0 + CONF0, CONF0_RESET | 1 << 1 | mask);
        line_send(&mut mcu, rxd, "01100101001", BIT);
        assert_eq!(mcu.get(UART0 + INT_RAW) & (PARITY_ERR | FRM_ERR), 0);
        assert_eq!(mcu.get(UART0 + FIFO), 0x53);
        line_send(&mut mcu, rxd, "01100101011", BIT);
        assert_eq!(mcu.get(UART0 + INT_RAW) & (PARITY_ERR | FRM_ERR), PARITY_ERR);
        assert_eq!(mcu.get(UART0 + STATUS) & 0x3FF, stored);
        mcu.set(UART0 + INT_CLR, PARITY_ERR);
        line_send(&mut mcu, rxd, "01100101000", BIT);
        assert_eq!(mcu.get(UART0 + INT_RAW) & (PARITY_ERR | FRM_ERR), FRM_ERR);
        assert_eq!(mcu.get(UART0 + STATUS) & 0x3FF, 2 * stored);
    }
}

/// Section 26.4.4: BRK_DET comes "when the RX data line remains logical low for
/// one NULL character transmission".
#[test]
fn a_line_that_stays_low_is_a_break() {
    let mut mcu = uart0();
    let rxd = bench(&mut mcu, "GPIO20");
    line_send(&mut mcu, rxd, "000000000000000000000000000000", BIT);
    assert_eq!(mcu.get(UART0 + INT_RAW) & BRK_DET, BRK_DET);
    // It is one frame, however long it is.
    assert_eq!(mcu.get(UART0 + STATUS) & 0x3FF, 1);
}

/// Section 26.4.11: GLITCH_DET comes "when the receiver detects a glitch in the
/// middle of the start bit".
#[test]
fn a_short_low_pulse_is_a_glitch() {
    let mut mcu = uart0();
    let rxd = bench(&mut mcu, "GPIO20");
    line_send(&mut mcu, rxd, "0", Time::from_us(4));
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(mcu.get(UART0 + INT_RAW) & GLITCH_DET, GLITCH_DET);
    assert_eq!(mcu.get(UART0 + STATUS) & 0x3FF, 0);
}

/// Section 26.4.9.1: "When ctsn_in of IU0 is low, IU0 is allowed to send data;
/// when ctsn_in is high, IU0 is not allowed", and an edge has an interrupt.
#[test]
fn cts_holds_the_transmitter() {
    let mut mcu = uart0();
    mcu.set(IO_MUX + 4 + 4 * 5, 1 << 12 | 1 << 9);
    let cts = bench(&mut mcu, "GPIO5");
    mcu.drive(cts, Drive::High);
    input_connect(&mut mcu, 7, 5);
    wait(&mut mcu, BIT);
    assert_eq!(mcu.get(UART0 + INT_RAW) & CTS_CHG, CTS_CHG);
    assert_eq!(mcu.get(UART0 + STATUS) >> 14 & 1, 1);
    mcu.set(UART0 + INT_CLR, CTS_CHG);
    mcu.set(UART0 + CONF0, CONF0_RESET | TX_FLOW_EN);
    let from = mcu.now();
    mcu.set(UART0 + FIFO, 0x55);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(falls(&mcu, "GPIO21", from), []);
    mcu.drive(cts, Drive::Low);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(falls(&mcu, "GPIO21", from).len(), 5);
    assert_eq!(mcu.get(UART0 + INT_RAW) & CTS_CHG, CTS_CHG);
}

/// Section 26.4.9.1: RTS follows UART_SW_RTS, which has it low, or with
/// UART_RX_FLOW_EN "is pulled high when data in Rx_FIFO exceeds
/// UART_RX_FLOW_THRHD". DTR follows UART_SW_DTR.
#[test]
fn rts_stops_the_other_side_and_dtr_follows_its_bit() {
    let mut mcu = uart0();
    output_connect(&mut mcu, 4, 7);
    output_connect(&mut mcu, 5, 8);
    let lines = |mcu: &Standalone| ["GPIO4", "GPIO5"].map(|pad| level(mcu, pad));
    assert_eq!(lines(&mcu), [Level::High; 2]);
    mcu.set(UART0 + CONF0, CONF0_RESET | SW_RTS);
    assert_eq!(lines(&mcu), [Level::Low, Level::High]);
    mcu.set(UART0 + CONF0, CONF0_RESET | SW_DTR);
    assert_eq!(lines(&mcu), [Level::High, Level::Low]);
    assert_eq!(mcu.get(UART0 + STATUS) >> 29, 0b110);

    mcu.set(UART0 + MEM_CONF, MEM_CONF_RESET | 1 << 7);
    mcu.set(UART0 + CONF1, CONF1_RESET | RX_FLOW_EN);
    let rxd = bench(&mut mcu, "GPIO20");
    line_send(&mut mcu, rxd, &frame(1), BIT);
    assert_eq!(lines(&mcu)[0], Level::Low);
    line_send(&mut mcu, rxd, &frame(2), BIT);
    assert_eq!(lines(&mcu)[0], Level::High);
    mcu.get(UART0 + FIFO);
    assert_eq!(lines(&mcu)[0], Level::Low);
}

/// Section 26.4.9.1: "UART output signal txd_out is connected to its input
/// signal rxd_in, rtsn_out is connected to ctsn_in, and dtrn_out is connected
/// to dsrn_out".
#[test]
fn a_loopback_connects_the_outputs_to_the_inputs() {
    let mut mcu = uart0();
    mcu.set(UART0 + CONF0, CONF0_RESET | LOOPBACK);
    for byte in [0x31, 0x32] {
        mcu.set(UART0 + FIFO, byte);
    }
    wait(&mut mcu, Time::from_us(220));
    assert_eq!([mcu.get(UART0 + FIFO), mcu.get(UART0 + FIFO)], [0x31, 0x32]);
    mcu.set(UART0 + INT_CLR, u32::MAX);
    mcu.set(UART0 + CONF0, CONF0_RESET | LOOPBACK | SW_RTS | SW_DTR);
    assert_eq!(mcu.get(UART0 + INT_RAW) & (CTS_CHG | DSR_CHG), CTS_CHG | DSR_CHG);
    assert_eq!(mcu.get(UART0 + STATUS) >> 13 & 3, 0);
}

/// As on an ESP32-C3 of revision 0.4, though the manual has it as write-only.
#[test]
fn the_register_that_clears_interrupts_reads_as_zero() {
    let mut mcu = uart0();
    mcu.set(UART0 + INT_CLR, u32::MAX);
    assert_eq!(mcu.get(UART0 + INT_CLR), 0);
}

/// Section 26.5.1.1: with UART_UPDATE_CTRL clear, the synchronous registers
/// take effect after UART_REG_UPDATE is written, which hardware clears.
#[test]
fn the_synchronous_registers_wait_for_reg_update() {
    let mut mcu = uart0();
    mcu.set(UART0 + ID, 0x500);
    mcu.set(UART0 + CONF0, CONF0_RESET | TXD_INV);
    wait(&mut mcu, BIT);
    assert_eq!(level(&mcu, "GPIO21"), Level::High);
    assert_eq!(mcu.get(UART0 + CONF0), CONF0_RESET | TXD_INV);
    mcu.set(UART0 + ID, 0x8000_0500);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!((level(&mcu, "GPIO21"), mcu.get(UART0 + ID)), (Level::Low, 0x500));
    // Without a core clock it does not end.
    mcu.set(UART0 + CLK_CONF, 3 << 20);
    mcu.set(UART0 + ID, 0x8000_0500);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.get(UART0 + ID), 0x8000_0500);
}

/// Section 26.4.1 has no source for a SCLK_SEL of 0. The boot ROM writes it on
/// its way to another, and sends nothing until then.
#[test]
fn a_uart_has_no_clock_to_send_with_while_none_is_selected() {
    let mut mcu = uart0();
    mcu.set(UART0 + CLK_CONF, CLOCKS_ON);
    assert_eq!(mcu.get(UART0 + CLK_CONF), CLOCKS_ON);
    assert_refuses(mcu.try_set(UART0 + FIFO, 0), "a SCLK_SEL of 0");
    let mut mcu = uart0();
    mcu.set(UART0 + CLK_CONF, CLOCKS_ON);
    mcu.set(UART0 + CLK_CONF, XTAL);
    let from = mcu.now();
    mcu.set(UART0 + FIFO, 0);
    wait(&mut mcu, Time::from_us(10));
    assert_eq!(falls(&mcu, "GPIO21", from).len(), 1);
}

/// Section 26.4.1: "The clock for the UART transmitter and the UART receiver
/// can be controlled independently".
#[test]
fn the_transmitter_stops_with_its_clock() {
    let mut mcu = uart0();
    mcu.set(UART0 + CLK_CONF, XTAL & !(1 << 24));
    let from = mcu.now();
    mcu.set(UART0 + FIFO, 0);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(falls(&mcu, "GPIO21", from), []);
    mcu.set(UART0 + CLK_CONF, XTAL);
    wait(&mut mcu, Time::from_us(50));
    assert_eq!(level(&mcu, "GPIO21"), Level::Low);
    // The frame waits in the middle, and goes on.
    mcu.set(UART0 + CLK_CONF, XTAL & !(1 << 24));
    wait(&mut mcu, Time::from_us(100));
    mcu.set(UART0 + CLK_CONF, XTAL);
    wait(&mut mcu, Time::from_us(60));
    let low = levels(&mcu, "GPIO21", falls(&mcu, "GPIO21", from)[0])[1].0;
    assert!((1898..=1905).contains(&low), "{low}");
}

/// Table 8.3-1: UART0 is the source 21 and UART1 the source 22.
#[test]
fn each_uart_has_its_interrupt() {
    for (uart, bit) in [(UART0, 21), (UART1, 22)] {
        let mut mcu = chip(iram!(
            "
            # The sources' status, in a0 and a1.
            lui s0, 0x600C2
            1:
            lw a0, 0xF8(s0)
            lw a1, 0xFC(s0)
            j 1b
            "
        ));
        mcu.run(30).unwrap();
        assert_eq!(mcu.cpu.x(10), 0);
        mcu.set(uart + INT_ENA, TXFIFO_EMPTY);
        mcu.run(30).unwrap();
        assert_eq!((mcu.get(uart + INT_ST), mcu.cpu.x(10)), (TXFIFO_EMPTY, 1 << bit));
    }
}

/// Table 16.3-2: SYSTEM_UART_RST.
#[test]
fn a_reset_of_a_uart_leaves_the_pins_to_the_others() {
    let mut mcu = uart0();
    output_connect(&mut mcu, 4, 6);
    mcu.set(ENABLE_W1TS, 1 << 5);
    output_connect(&mut mcu, 5, 6);
    mcu.set(UART0 + FIFO, 0);
    wait(&mut mcu, Time::from_us(50));
    // GPIO5 was the UART's and is the GPIO's now.
    mcu.set(GPIO + 0x554 + 4 * 5, 0x80);
    mcu.set(PERIP_RST_EN0, 1 << 2);
    let lines = ["GPIO4", "GPIO5", "GPIO21"].map(|pad| level(&mcu, pad));
    assert_eq!(lines, [Level::High, Level::Low, Level::High]);
    mcu.set(PERIP_RST_EN0, 0);
    assert_eq!(mcu.get(UART0 + CLKDIV), 0x2B6);
    assert_eq!(mcu.get(UART0 + STATUS) >> 16 & 0x3FF, 0);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(level(&mcu, "GPIO4"), Level::High);
}

/// Section 26.4.1: UART_RST_CORE resets the transmitter and the receiver.
#[test]
fn rst_core_ends_what_is_sent() {
    let mut mcu = uart0();
    mcu.set(UART0 + FIFO, 0);
    wait(&mut mcu, Time::from_us(50));
    mcu.set(UART0 + CLK_CONF, XTAL | 1 << 23);
    assert_eq!(level(&mcu, "GPIO21"), Level::High);
    mcu.set(UART0 + CLK_CONF, XTAL);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!((level(&mcu, "GPIO21"), mcu.get(UART0 + FSM_STATUS)), (Level::High, 0));
}

#[test]
fn a_line_that_floats_is_a_finding() {
    let mut mcu = uart0();
    bench(&mut mcu, "GPIO20");
    // Without the pull-up.
    let result = mcu.try_set(IO_MUX + 4 + 4 * 20, 1 << 9);
    let result = result.and_then(|()| mcu.run(10).map(|_| ()));
    assert_refuses(result, "a UART's RXD");
}

#[test]
fn what_has_no_model_is_a_fault() {
    for (offset, value, what) in [
        (0x18, 1 << 8, "the filter of a UART's input"),
        (CONF0, CONF0_RESET | 1 << 16, "IrDA"),
        (CONF0, CONF0_RESET | 1 << 27, "the detection of a UART's baud rate"),
        (CONF0, CONF0_RESET & !(3 << 4), "a STOP_BIT_NUM of 0"),
        (CONF1, 1 << 18, "DIS_RX_DAT_OVF"),
        (0x34, 1, "a UART's flow control by software"),
        (0x4C, 1, "RS485"),
        (INT_ENA, 1 << 18, "the detection of AT_CMD characters"),
        (MEM_CONF, MEM_CONF_RESET + (1 << 4), "another size than 128 bytes"),
        (MEM_CONF, MEM_CONF_RESET | 1 << 26, "without its power"),
        (CLK_CONF, XTAL | 1 << 6, "a fraction in the divider"),
        (CLKDIV, 0, "a CLKDIV of 0"),
        (STATUS, 0, "a write to a read-only register"),
    ] {
        assert_refuses(uart0().try_set(UART0 + offset, value), what);
    }
    for (offset, what) in [(0x28, "LOWPULSE"), (0x64, "MEM_TX_STATUS")] {
        assert_refuses(uart0().try_get(UART0 + offset), what);
    }
}

/// Table 16.3-2: SYSTEM_UART_CLK_EN and SYSTEM_UART_MEM_CLK_EN.
#[test]
fn a_uart_needs_its_clock_and_that_of_its_ram() {
    let mut mcu = uart0();
    mcu.set(PERIP_CLK_EN0, ENABLES & !(1 << 24));
    assert_refuses(mcu.try_set(UART0 + FIFO, 0), "SYSTEM_UART_MEM_CLK_EN");
    mcu.set(PERIP_CLK_EN0, ENABLES & !(1 << 2));
    assert_refuses(mcu.try_get(UART0 + STATUS), "clock is off");
    let what = "a reset of the UARTs' RAM";
    assert_refuses(mcu.try_set(PERIP_RST_EN0, 1 << 24), what);
}

/// ESP-IDF turns UART0 off and holds it in reset if its console is elsewhere,
/// and prints through the boot ROM after that. This looks at STATUS for room
/// and writes to the FIFO. On an ESP32-C3 of revision 0.4 STATUS reads 0 then.
#[test]
fn a_uart_that_is_held_in_reset_takes_writes_without_effect() {
    let mut mcu = uart0();
    mcu.set(PERIP_CLK_EN0, ENABLES & !(1 << 2));
    mcu.set(PERIP_RST_EN0, 1 << 2);
    let begin = mcu.now();
    mcu.set(UART0 + FIFO, 0x55);
    assert_eq!(mcu.get(UART0 + STATUS), 0);
    mcu.set(PERIP_RST_EN0, 0);
    mcu.set(PERIP_CLK_EN0, ENABLES);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(falls(&mcu, "GPIO21", begin), []);
    assert_eq!(mcu.get(UART0 + STATUS) >> 16 & 0xFF, 0, "TXFIFO_CNT");
}
