//! The UARTEs, and the UART that shares UARTE0's registers. 4413_417 v1.11
//! sections 6.33 and 6.34.

use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, idle, level, program, skip, until, word};

const UARTE0: u32 = 0x4000_2000;
const UARTE1: u32 = 0x4002_8000;

const STARTRX: u32 = 0x000;
const STOPRX: u32 = 0x004;
const STARTTX: u32 = 0x008;
const STOPTX: u32 = 0x00C;
const SUSPEND: u32 = 0x01C;
const FLUSHRX: u32 = 0x02C;
const CTS: u32 = 0x100;
const NCTS: u32 = 0x104;
const RXDRDY: u32 = 0x108;
const ENDRX: u32 = 0x110;
const TXDRDY: u32 = 0x11C;
const ENDTX: u32 = 0x120;
const ERROR: u32 = 0x124;
const RXTO: u32 = 0x144;
const RXSTARTED: u32 = 0x14C;
const TXSTARTED: u32 = 0x150;
const TXSTOPPED: u32 = 0x158;
const SHORTS: u32 = 0x200;
const INTENSET: u32 = 0x304;
const ERRORSRC: u32 = 0x480;
const ENABLE: u32 = 0x500;
const PSEL_RTS: u32 = 0x508;
const PSEL_TXD: u32 = 0x50C;
const PSEL_CTS: u32 = 0x510;
const PSEL_RXD: u32 = 0x514;
const RXD: u32 = 0x518;
const TXD: u32 = 0x51C;
const BAUDRATE: u32 = 0x524;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53C;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54C;
const CONFIG: u32 = 0x56C;

/// ENABLE.
const UART: u32 = 4;
const UARTE: u32 = 8;

const BAUD_1M: u32 = 0x1000_0000;
/// The cycles of a bit at a megabaud, and of a frame with a stop bit.
const BIT: u64 = 64;
const FRAME: u64 = 10 * BIT;
/// tUARTE,START, 1 µs.
const START: u64 = 64;

/// CONFIG.
const HWFC: u32 = 1;
const PARITY: u32 = 7 << 1;
const TWO_STOP: u32 = 1 << 4;

/// ERRORSRC.
const OVERRUN: u32 = 1;
const PARITY_ERROR: u32 = 1 << 1;
const FRAMING: u32 = 1 << 2;
const BREAK: u32 = 1 << 3;

const P0: u32 = 0x5000_0000;
/// PIN_CNF: an input with a pull-up.
const PULLED_UP: u32 = 3 << 2;

/// Where the tests have their buffers.
const RAM: u32 = 0x2000_0100;

/// A chip whose UART at `base` is enabled as `enable` says, at a megabaud, with
/// TXD on P0.06, RXD on P0.08, RTS on P0.05 and CTS on P0.07.
fn enabled(base: u32, enable: u32, config: u32) -> Standalone {
    let mut mcu = idle();
    for pin in [7, 8] {
        mcu.set(P0 + 0x700 + 4 * pin, PULLED_UP);
    }
    for (register, value) in [
        (PSEL_RTS, 5),
        (PSEL_TXD, 6),
        (PSEL_CTS, 7),
        (PSEL_RXD, 8),
        (BAUDRATE, BAUD_1M),
        (CONFIG, config),
        (ENABLE, enable),
    ] {
        mcu.set(base + register, value);
    }
    until(&mut mcu, 1000);
    mcu
}

fn uarte(config: u32) -> Standalone {
    enabled(UARTE0, UARTE, config)
}

/// Start sending `bytes` from the RAM.
fn send(mcu: &mut Standalone, base: u32, bytes: [u8; 4], count: u32) {
    program(mcu, RAM, u32::from_le_bytes(bytes));
    mcu.set(base + TXD_PTR, RAM);
    mcu.set(base + TXD_MAXCNT, count);
    mcu.set(base + STARTTX, 1);
}

/// Start receiving to a buffer of `size` bytes at `address`.
fn receive(mcu: &mut Standalone, address: u32, size: u32) {
    mcu.set(UARTE0 + RXD_PTR, address);
    mcu.set(UARTE0 + RXD_MAXCNT, size);
    mcu.set(UARTE0 + STARTRX, 1);
}

/// The levels on TXD in the middle of `count` bits of `bit` cycles, of which
/// the first starts at the cycle `start`.
fn bits(mcu: &mut Standalone, start: u64, bit: u64, count: u64) -> Vec<u8> {
    let bits = (0..count).map(|n| {
        until(mcu, start + n * bit + bit / 2);
        u8::from(level(mcu, "P0.06") == Level::High)
    });
    bits.collect()
}

/// Have `driver` send `levels` from the cycle `start` on, a megabaud's bit for
/// each, and end high.
fn line_send(mcu: &mut Standalone, driver: DriverId, start: u64, levels: &[u8]) {
    for (n, &high) in levels.iter().chain([&1]).enumerate() {
        let at = mcu.time_of_cycle(start + n as u64 * BIT);
        mcu.driver_schedule(driver, if high != 0 { Drive::High } else { Drive::Low }, at);
    }
}

/// The frame of `byte`, with a stop bit and no parity.
fn frame(byte: u8) -> Vec<u8> {
    let data = (0..8).map(|n| byte >> n & 1);
    [0].into_iter().chain(data).chain([1]).collect()
}

/// Have `driver` send `bytes`, right after each other. Returns the cycle at
/// which the last frame ends.
fn bytes_send(mcu: &mut Standalone, driver: DriverId, start: u64, bytes: &[u8]) -> u64 {
    let levels: Vec<_> = bytes.iter().flat_map(|&byte| frame(byte)).collect();
    line_send(mcu, driver, start, &levels);
    start + bytes.len() as u64 * FRAME
}

/// A chip that receives to a buffer of `size` bytes, and the test bench's
/// driver on RXD, which is high. The receiver listens at cycle 2000.
fn receiving(config: u32, size: u32) -> (Standalone, DriverId) {
    let mut mcu = uarte(config);
    let line = bench(&mut mcu, "P0.08");
    mcu.sim.drive(line, Drive::High);
    receive(&mut mcu, RAM, size);
    until(&mut mcu, 2000);
    (mcu, line)
}

/// The events of `registers`, which it clears.
fn events<const N: usize>(mcu: &mut Standalone, registers: [u32; N]) -> [u32; N] {
    registers.map(|event| {
        let came = mcu.get(UARTE0 + event);
        mcu.set(UARTE0 + event, 0);
        came
    })
}

fn why(result: Result<impl std::fmt::Debug, microsim_core::Fault>) -> String {
    result.unwrap_err().to_string()
}

/// Section 6.34.2, and the frame of figure 197: the bits of a byte come with
/// the "Least significant bit (LSB) first" (section 6.34).
#[test]
fn a_buffer_is_sent_from_the_ram() {
    for base in [UARTE0, UARTE1] {
        let mut mcu = enabled(base, UARTE, 0);
        assert_eq!(level(&mcu, "P0.06"), Level::High);
        send(&mut mcu, base, [0x55, 0xC1, 0, 0], 2);
        let sent = bits(&mut mcu, 1000 + START, BIT, 21);
        assert_eq!(sent, [frame(0x55), frame(0xC1), vec![1]].concat());
        assert_eq!(mcu.get(base + TXD_AMOUNT), 2);
    }
}

/// Section 6.34.10.1: tUARTE,START, "to transmission started", is 1 µs. The
/// document has no time for TXSTARTED, by which TXD.PTR is free for the next
/// buffer (section 6.34.1). TXDRDY comes "After each byte has
/// been sent", and ENDTX "When all bytes in the TXD buffer [...] have been
/// transmitted".
#[test]
fn the_events_of_a_transmission_come_with_its_bytes() {
    let mut mcu = uarte(0);
    send(&mut mcu, UARTE0, [1, 2, 3, 4], 2);
    let all = [TXSTARTED, TXDRDY, ENDTX, TXSTOPPED];
    let start = 1000 + START;
    for (cycle, came) in [
        (1001, [1, 0, 0, 0]),
        (start + FRAME - 1, [0, 0, 0, 0]),
        (start + FRAME, [0, 1, 0, 0]),
        (start + 2 * FRAME - 1, [0, 0, 0, 0]),
        (start + 2 * FRAME, [0, 1, 1, 0]),
        (start + 5 * FRAME, [0, 0, 0, 0]),
    ] {
        until(&mut mcu, cycle);
        assert_eq!(events(&mut mcu, all), came, "{cycle}");
    }
    mcu.set(UARTE0 + STOPTX, 1);
    skip(&mut mcu, 1);
    assert_eq!(events(&mut mcu, all), [0, 0, 0, 1]);
}

/// Section 6.34.9.27, the table's actual rates, from 16 MHz and with the
/// accuracy that it gives them in.
#[test]
fn each_baud_rate_has_the_tables_actual_rate() {
    for (value, rate) in [
        (0x0004_F000, 1205),
        (0x0009_D000, 2396),
        (0x0013_B000, 4808),
        (0x0027_5000, 9598),
        (0x003A_F000, 14401),
        (0x004E_A000, 19208),
        (0x0075_C000, 28777),
        (0x0080_0000, 31250),
        (0x009D_0000, 38369),
        (0x00E5_0000, 55944),
        (0x00EB_0000, 57554),
        (0x013A_9000, 76923),
        (0x01D6_0000, 115_108),
        (0x03B0_0000, 231_884),
        (0x0400_0000, 250_000),
        (0x0740_0000, 457_143),
        (0x0F00_0000, 941_176),
        (0x1000_0000, 1_000_000),
    ] {
        let mut mcu = uarte(0);
        mcu.set(UARTE0 + BAUDRATE, value);
        send(&mut mcu, UARTE0, [0x55, 0, 0, 0], 1);
        // The rates are those of whole periods of the 16 MHz clock, of 4
        // cycles.
        let bit = (1 << 32) / u64::from(value) * 4;
        let end = 1000 + START + 10 * bit;
        until(&mut mcu, end - 1);
        assert_eq!(events(&mut mcu, [ENDTX]), [0], "{value:#x}");
        until(&mut mcu, end);
        assert_eq!(events(&mut mcu, [ENDTX]), [1], "{value:#x}");
        let actual = 64e6 / bit as f64;
        assert_eq!(actual.round() as u32, rate, "{value:#x}");
    }
}

/// Section 6.34.9.30: PARITY is "even parity", and STOP two stop bits.
#[test]
fn config_adds_a_parity_and_a_stop_bit() {
    let start = 1000 + START;
    for (byte, parity) in [(0b0000_0111, 1), (0b0000_0011, 0)] {
        let mut mcu = uarte(PARITY);
        send(&mut mcu, UARTE0, [byte, 0, 0, 0], 2);
        let sent = bits(&mut mcu, start, BIT, 12);
        assert_eq!(sent, [&frame(byte)[..9], &[parity, 1, 0]].concat());
    }
    let mut mcu = uarte(TWO_STOP);
    send(&mut mcu, UARTE0, [0, 0, 0, 0], 2);
    assert_eq!(bits(&mut mcu, start, BIT, 12), [&frame(0)[..], &[1, 0]].concat());
    let mut mcu = uarte(TWO_STOP);
    send(&mut mcu, UARTE0, [0, 0, 0, 0], 2);
    until(&mut mcu, start + 11 * BIT - 1);
    assert_eq!(events(&mut mcu, [TXDRDY]), [0]);
    until(&mut mcu, start + 11 * BIT);
    assert_eq!(events(&mut mcu, [TXDRDY]), [1]);
}

/// "If the ENDTX event has not already been generated when the UARTE
/// transmitter has come to a stop, the UARTE will generate the ENDTX event
/// explicitly even though all bytes in the TXD buffer [...] have not been
/// transmitted."
#[test]
fn a_transmission_can_be_stopped() {
    let mut mcu = uarte(0);
    send(&mut mcu, UARTE0, [1, 2, 3, 4], 4);
    let start = 1000 + START;
    until(&mut mcu, start + FRAME + 5 * BIT);
    mcu.set(UARTE0 + STOPTX, 1);
    until(&mut mcu, start + 2 * FRAME - 1);
    assert_eq!(events(&mut mcu, [ENDTX, TXSTOPPED]), [0, 0]);
    until(&mut mcu, start + 2 * FRAME);
    assert_eq!(events(&mut mcu, [ENDTX, TXSTOPPED]), [1, 1]);
    assert_eq!(mcu.get(UARTE0 + TXD_AMOUNT), 2);
    assert_eq!(bits(&mut mcu, start + 2 * FRAME, BIT, 10), [1; 10]);
}

/// "The .PTR and .MAXCNT registers are double-buffered."
#[test]
fn the_next_buffer_can_be_set_while_one_is_sent() {
    let mut mcu = uarte(0);
    program(&mut mcu, RAM + 4, 0x42);
    send(&mut mcu, UARTE0, [0x18, 0, 0, 0], 1);
    until(&mut mcu, 1000 + START + 1);
    mcu.set(UARTE0 + TXD_PTR, RAM + 4);
    assert_eq!(bits(&mut mcu, 1000 + START, BIT, 10), frame(0x18));
    until(&mut mcu, 2000);
    mcu.set(UARTE0 + STARTTX, 1);
    assert_eq!(bits(&mut mcu, 2000 + START, BIT, 10), frame(0x42));
}

/// Section 6.34.3: RXDRDY "For each byte received", and ENDRX "when it has
/// filled up the RX buffer".
#[test]
fn bytes_are_received_to_the_ram() {
    let (mut mcu, line) = receiving(0, 3);
    let all = [RXSTARTED, RXDRDY, ENDRX, ERROR];
    assert_eq!(events(&mut mcu, all), [1, 0, 0, 0]);
    bytes_send(&mut mcu, line, 2000, &[0x55, 0xC1, 0x00]);
    for n in 1..=3 {
        until(&mut mcu, 2000 + n * FRAME);
        assert_eq!(events(&mut mcu, all), [0, 1, u32::from(n == 3), 0]);
    }
    assert_eq!(word(&mcu, RAM), 0x0000_C155);
    assert_eq!(mcu.get(UARTE0 + RXD_AMOUNT), 3);
}

/// The receiver starts 1 µs after STARTRX (section 6.34.10.1): it does not see
/// a start bit before that. RXD.PTR is free for the next buffer "immediately
/// after the RXSTARTED event" (section 6.34.3), for which there is no time.
#[test]
fn a_receiver_starts_after_a_microsecond() {
    for (early, received) in [(BIT, 0), (0, 1)] {
        let mut mcu = uarte(0);
        let line = bench(&mut mcu, "P0.08");
        mcu.sim.drive(line, Drive::High);
        skip(&mut mcu, 10);
        let now = mcu.cycles();
        receive(&mut mcu, RAM, 1);
        assert_eq!(events(&mut mcu, [RXSTARTED]), [1]);
        let start = now + START + 2 - early;
        bytes_send(&mut mcu, line, start, &[0xFF]);
        until(&mut mcu, start + FRAME);
        assert_eq!(events(&mut mcu, [ENDRX, ERROR]), [received, 0]);
    }
}

/// A sender whose clock is 2 % off is still understood.
#[test]
fn a_byte_at_another_rate_is_received() {
    for bit in [62.7, 65.3] {
        let (mut mcu, line) = receiving(0, 1);
        for (n, high) in frame(0xA5).into_iter().enumerate() {
            let at = mcu.time_of_cycle(2000 + (n as f64 * bit) as u64);
            mcu.driver_schedule(line, if high != 0 { Drive::High } else { Drive::Low }, at);
        }
        until(&mut mcu, 3000);
        assert_eq!(events(&mut mcu, [ENDRX, ERROR]), [1, 0]);
        assert_eq!(word(&mcu, RAM), 0xA5);
    }
}

/// Figure 198: with the shortcut from ENDRX to STARTRX, bytes go on to the next
/// buffer, whose address firmware has written after RXSTARTED.
#[test]
fn reception_goes_on_in_the_next_buffer() {
    let (mut mcu, line) = receiving(0, 2);
    mcu.set(UARTE0 + SHORTS, 1 << 5);
    mcu.set(UARTE0 + RXD_PTR, RAM + 8);
    let end = bytes_send(&mut mcu, line, 2000, &[1, 2, 3, 4]);
    until(&mut mcu, end);
    assert_eq!([word(&mcu, RAM), word(&mcu, RAM + 8)], [0x0201, 0x0403]);
    assert_eq!(events(&mut mcu, [ENDRX, RXSTARTED, ERROR]), [1, 1, 0]);
}

/// "Data received when the internal RX FIFO is filled up, will be lost." Bytes
/// that come after ENDRX wait there for the next buffer. On an nRF52840-QIAA-D
/// six did, and from the seventh on they were lost, with OVERRUN.
#[test]
fn bytes_without_a_buffer_wait_in_the_fifo() {
    let (mut mcu, line) = receiving(0, 1);
    let end = bytes_send(&mut mcu, line, 2000, &[1, 2, 3, 4, 5, 6, 7]);
    until(&mut mcu, end);
    assert_eq!(events(&mut mcu, [ERROR]), [0]);
    let end = bytes_send(&mut mcu, line, end, &[0xFF]);
    until(&mut mcu, end);
    assert_eq!(events(&mut mcu, [ERROR]), [1]);
    assert_eq!(mcu.get(UARTE0 + ERRORSRC), OVERRUN);
    receive(&mut mcu, RAM + 4, 8);
    skip(&mut mcu, 2 * START);
    let end = mcu.cycles();
    let end = bytes_send(&mut mcu, line, end, &[8]);
    until(&mut mcu, end);
    assert_eq!([word(&mcu, RAM + 4), word(&mcu, RAM + 8)], [0x0504_0302, 0x08_0706]);
}

/// "the UARTE will generate the ENDRX event explicitly even though the RX
/// buffer is not full. In this scenario the ENDRX event will be generated
/// before the RXTO event", which comes after "a period of time equal to the
/// time needed to send four bytes".
#[test]
fn a_stopped_receiver_ends_its_buffer() {
    let (mut mcu, line) = receiving(0, 100);
    let end = bytes_send(&mut mcu, line, 2000, &[1, 2]);
    until(&mut mcu, end);
    mcu.set(UARTE0 + STOPRX, 1);
    until(&mut mcu, end + 4 * FRAME - 1);
    assert_eq!(events(&mut mcu, [ENDRX, RXTO]), [0, 0]);
    until(&mut mcu, end + 4 * FRAME);
    assert_eq!(events(&mut mcu, [ENDRX, RXTO]), [1, 1]);
    assert_eq!(mcu.get(UARTE0 + RXD_AMOUNT), 2);
    bytes_send(&mut mcu, line, end + 5 * FRAME, &[3]);
    until(&mut mcu, end + 7 * FRAME);
    assert_eq!(events(&mut mcu, [RXDRDY, ENDRX, RXTO]), [1, 0, 0]);
    assert_eq!(word(&mcu, RAM), 0x0201);
}

/// Figure 199: the bytes that come after STOPRX without a buffer are moved by
/// FLUSHRX, whose ENDRX comes "even if the RX FIFO was empty". On an
/// nRF52840-QIAA-D RXD.AMOUNT then kept the value of the transfer before.
#[test]
fn flushing_moves_what_came_after_the_stop() {
    let (mut mcu, line) = receiving(0, 1);
    until(&mut mcu, 2000 + FRAME);
    let start = bytes_send(&mut mcu, line, 2000 + FRAME, &[10]);
    until(&mut mcu, start);
    mcu.set(UARTE0 + STOPRX, 1);
    let end = bytes_send(&mut mcu, line, start, &[11, 12, 13, 14]);
    until(&mut mcu, end);
    assert_eq!(events(&mut mcu, [ENDRX, RXTO]), [1, 1]);
    mcu.set(UARTE0 + RXD_PTR, RAM + 4);
    mcu.set(UARTE0 + RXD_MAXCNT, 5);
    for _ in 0..2 {
        mcu.set(UARTE0 + FLUSHRX, 1);
        skip(&mut mcu, 10);
        assert_eq!(events(&mut mcu, [ENDRX, RXTO]), [1, 0]);
        assert_eq!(mcu.get(UARTE0 + RXD_AMOUNT), 4);
        assert_eq!(word(&mcu, RAM + 4), 0x0E0D_0C0B);
    }
}

/// The shortcut from ENDRX to STOPRX (section 6.34.9.17).
#[test]
fn a_full_buffer_can_stop_the_receiver() {
    let (mut mcu, line) = receiving(0, 1);
    mcu.set(UARTE0 + SHORTS, 1 << 6);
    let end = bytes_send(&mut mcu, line, 2000, &[1]);
    until(&mut mcu, end + 4 * FRAME);
    assert_eq!(events(&mut mcu, [ENDRX, RXTO]), [1, 1]);
}

/// "software shall wait until the TXSTOPPED and/or RXTO event is received in
/// response" to a STOPTX or a STOPRX, which "may not be always needed (the
/// peripheral might already be stopped)" (section 6.34.7).
#[test]
fn stopping_what_is_stopped_gives_the_events_too() {
    let mut mcu = uarte(0);
    mcu.set(UARTE0 + STOPTX, 1);
    mcu.set(UARTE0 + STOPRX, 1);
    until(&mut mcu, 1000 + 4 * FRAME);
    assert_eq!(events(&mut mcu, [TXSTOPPED, RXTO, ENDTX, ENDRX]), [1, 1, 0, 0]);
}

/// Section 6.34.4: "If the error was a parity error, the received byte will
/// still be transferred into Data RAM".
#[test]
fn a_byte_with_a_wrong_parity_is_an_error_and_stored() {
    let (mut mcu, line) = receiving(PARITY, 2);
    let data = &frame(0x07)[..9];
    line_send(&mut mcu, line, 2000, &[data, &[1, 1]].concat());
    until(&mut mcu, 3000);
    assert_eq!(events(&mut mcu, [ERROR, RXDRDY]), [0, 1]);
    line_send(&mut mcu, line, 3000, &[data, &[0, 1]].concat());
    until(&mut mcu, 4000);
    assert_eq!(events(&mut mcu, [ERROR, ENDRX]), [1, 1]);
    assert_eq!(mcu.get(UARTE0 + ERRORSRC), PARITY_ERROR);
    assert_eq!(word(&mcu, RAM), 0x0707);
}

/// "If there was a framing error (wrong stop bit), that specific byte will NOT
/// be stored into Data RAM, but following incoming bytes will."
#[test]
fn a_byte_without_a_stop_bit_is_an_error_and_dropped() {
    let (mut mcu, line) = receiving(0, 2);
    line_send(&mut mcu, line, 2000, &[&frame(0x07)[..9], &[0]].concat());
    until(&mut mcu, 3000);
    assert_eq!(events(&mut mcu, [ERROR, RXDRDY]), [1, 0]);
    assert_eq!(mcu.get(UARTE0 + ERRORSRC), FRAMING);
    let end = bytes_send(&mut mcu, line, 3000, &[1, 2]);
    until(&mut mcu, end);
    assert_eq!(events(&mut mcu, [ERROR, ENDRX]), [0, 1]);
    assert_eq!(word(&mcu, RAM), 0x0201);
}

/// "Another ERROR event, in the form of a break condition, will be generated if
/// the RXD line is held active low for longer than the length of a data frame.
/// Effectively, a framing error is always generated before a break condition
/// occurs."
#[test]
fn a_line_that_stays_low_is_a_break() {
    for (low, source) in [(10, FRAMING), (11, FRAMING | BREAK)] {
        let (mut mcu, line) = receiving(0, 2);
        line_send(&mut mcu, line, 2000, &vec![0; low]);
        until(&mut mcu, 2000 + FRAME - 1);
        assert_eq!(events(&mut mcu, [ERROR]), [1]);
        assert_eq!(mcu.get(UARTE0 + ERRORSRC), FRAMING);
        until(&mut mcu, 4000);
        assert_eq!(events(&mut mcu, [ERROR, RXDRDY]), [u32::from(low == 11), 0]);
        assert_eq!(mcu.get(UARTE0 + ERRORSRC), source);
        // Each is cleared by a 1.
        mcu.set(UARTE0 + ERRORSRC, FRAMING);
        assert_eq!(mcu.get(UARTE0 + ERRORSRC), source & !FRAMING);
    }
}

#[test]
fn a_pulse_shorter_than_half_a_bit_starts_no_frame() {
    let (mut mcu, line) = receiving(0, 2);
    mcu.sim.drive(line, Drive::Low);
    skip(&mut mcu, BIT / 2 - 4);
    mcu.sim.drive(line, Drive::High);
    skip(&mut mcu, 2 * FRAME);
    assert_eq!(events(&mut mcu, [ERROR, RXDRDY]), [0, 0]);
}

/// "a transmission will be automatically suspended when CTS is deactivated and
/// resumed when CTS is activated again", and "A byte that is in transmission
/// when CTS is deactivated will be fully transmitted before". CTS is active low
/// (section 6.33.2).
#[test]
fn cts_holds_a_transmission_back() {
    let mut mcu = uarte(HWFC);
    let cts = bench(&mut mcu, "P0.07");
    mcu.sim.drive(cts, Drive::Low);
    skip(&mut mcu, 10);
    assert_eq!(events(&mut mcu, [CTS, NCTS]), [1, 0]);
    until(&mut mcu, 1100);
    send(&mut mcu, UARTE0, [0x33, 0x55, 0, 0], 2);
    let start = 1100 + START;
    until(&mut mcu, start + BIT);
    mcu.sim.drive(cts, Drive::High);
    skip(&mut mcu, 10);
    assert_eq!(events(&mut mcu, [CTS, NCTS]), [0, 1]);
    let sent = bits(&mut mcu, start + 2 * BIT, BIT, 18);
    assert_eq!(sent, [&frame(0x33)[2..], &[1; 10]].concat());
    until(&mut mcu, 5000);
    mcu.sim.drive(cts, Drive::Low);
    // The next edge of the clock sees the pin.
    assert_eq!(bits(&mut mcu, 5000, BIT, 10), frame(0x55));
    until(&mut mcu, 6000);
    assert_eq!(events(&mut mcu, [ENDTX]), [1]);
}

/// "the RTS signal will be deactivated when the receiver is stopped via the
/// STOPRX task or when the UARTE is only able to receive four more bytes in its
/// internal RX FIFO."
#[test]
fn rts_is_active_while_there_is_room() {
    let mut mcu = uarte(HWFC);
    let line = bench(&mut mcu, "P0.08");
    mcu.sim.drive(line, Drive::High);
    let rts = |mcu: &Standalone| level(mcu, "P0.05") == Level::Low;
    assert!(!rts(&mcu));
    receive(&mut mcu, RAM, 1);
    until(&mut mcu, 2000);
    assert!(rts(&mcu));
    let end = bytes_send(&mut mcu, line, 2000, &[1]);
    until(&mut mcu, end);
    assert!(rts(&mcu));
    // There is no buffer for these.
    let end = bytes_send(&mut mcu, line, end, &[2]);
    until(&mut mcu, end);
    assert!(rts(&mcu));
    let end = bytes_send(&mut mcu, line, end, &[3]);
    until(&mut mcu, end);
    assert!(!rts(&mcu));
    mcu.set(UARTE0 + RXD_MAXCNT, 2);
    mcu.set(UARTE0 + STARTRX, 1);
    skip(&mut mcu, START);
    assert!(rts(&mcu));
    mcu.set(UARTE0 + STOPRX, 1);
    skip(&mut mcu, 1);
    assert!(!rts(&mcu));
}

/// "If flow control is not enabled, the interface will behave as if the CTS and
/// RTS lines are kept active all the time." The pins stay the GPIO's here.
#[test]
fn without_flow_control_cts_is_not_looked_at() {
    let mut mcu = uarte(0);
    let cts = bench(&mut mcu, "P0.07");
    mcu.sim.drive(cts, Drive::High);
    send(&mut mcu, UARTE0, [0x33, 0, 0, 0], 1);
    until(&mut mcu, 1000 + START + FRAME);
    assert_eq!(events(&mut mcu, [ENDTX, CTS, NCTS]), [1, 0, 0]);
}

#[test]
fn an_event_requests_the_interrupt() {
    for (base, irq) in [(UARTE0, 2), (UARTE1, 40)] {
        let mut mcu = enabled(base, UARTE, 0);
        mcu.set(base + INTENSET, 1 << 8);
        send(&mut mcu, base, [0; 4], 1);
        assert!(!mcu.requested(irq));
        skip(&mut mcu, 2 * FRAME);
        assert!(mcu.requested(irq));
    }
}

/// Section 6.33.4: "Bytes are transmitted by writing to the TXD register. When
/// a byte has been successfully transmitted, the UART will generate a TXDRDY
/// event after which a new byte can be written".
#[test]
fn the_uart_sends_what_is_written_to_txd() {
    let mut mcu = enabled(UARTE0, UART, 0);
    mcu.set(UARTE0 + STARTTX, 1);
    for byte in [0x81, 0x55] {
        let start = mcu.cycles();
        mcu.set(UARTE0 + TXD, byte);
        assert_eq!(bits(&mut mcu, start, BIT, 10), frame(byte as u8));
        until(&mut mcu, start + FRAME - 1);
        assert_eq!(events(&mut mcu, [TXDRDY]), [0]);
        until(&mut mcu, start + FRAME);
        assert_eq!(events(&mut mcu, [TXDRDY]), [1]);
    }
    mcu.set(UARTE0 + STOPTX, 1);
    let undefined = "a write of TXD before STARTTX or TXDRDY";
    assert!(why(mcu.try_set(UARTE0 + TXD, 1)).contains(undefined));
}

/// Section 6.33.5: "The UART will generate an RXDRDY event every time a new
/// byte is moved to the RXD register", which is "generated first after" the one
/// before was read (figure 195). The FIFO has six bytes.
#[test]
fn the_uart_receives_to_rxd() {
    let mut mcu = enabled(UARTE0, UART, 0);
    let line = bench(&mut mcu, "P0.08");
    mcu.sim.drive(line, Drive::High);
    mcu.set(UARTE0 + STARTRX, 1);
    until(&mut mcu, 2000);
    let end = bytes_send(&mut mcu, line, 2000, &[1, 2, 3, 4, 5, 6]);
    until(&mut mcu, end);
    assert_eq!(events(&mut mcu, [ERROR]), [0]);
    let end = bytes_send(&mut mcu, line, end, &[7]);
    until(&mut mcu, end);
    assert_eq!(events(&mut mcu, [ERROR]), [1]);
    for byte in 1..=6 {
        assert_eq!(events(&mut mcu, [RXDRDY]), [1]);
        assert_eq!(mcu.get(UARTE0 + RXD), byte);
    }
    assert_eq!(events(&mut mcu, [RXDRDY]), [0]);
    assert!(why(mcu.try_get(UARTE0 + RXD)).contains("a read of RXD without RXDRDY"));
}

/// Section 6.33.5: "the UART will deactivate the RTS signal when there is only
/// space for four more bytes in the receiver FIFO", and "The RTS signal will
/// first be activated again when the FIFO has been emptied".
#[test]
fn the_uarts_rts_follows_its_fifo() {
    let mut mcu = enabled(UARTE0, UART, HWFC);
    let line = bench(&mut mcu, "P0.08");
    mcu.sim.drive(line, Drive::High);
    mcu.set(UARTE0 + STARTRX, 1);
    until(&mut mcu, 2000);
    let rts = |mcu: &Standalone| level(mcu, "P0.05") == Level::Low;
    let mut end = 2000;
    for active in [true, false, false] {
        end = bytes_send(&mut mcu, line, end, &[1]);
        until(&mut mcu, end);
        assert_eq!(rts(&mcu), active);
    }
    for active in [false, false, true] {
        mcu.get(UARTE0 + RXD);
        skip(&mut mcu, 1);
        assert_eq!(rts(&mcu), active);
    }
}

/// Section 6.33.6: "Following a SUSPEND task, an ongoing TXD byte transmission
/// will be completed before the UART is suspended", and the receiver does as
/// for a STOPRX.
#[test]
fn the_uart_can_be_suspended() {
    let mut mcu = enabled(UARTE0, UART, 0);
    mcu.set(UARTE0 + STARTTX, 1);
    mcu.set(UARTE0 + STARTRX, 1);
    mcu.set(UARTE0 + TXD, 0x55);
    until(&mut mcu, 1000 + 3 * BIT);
    mcu.set(UARTE0 + SUSPEND, 1);
    until(&mut mcu, 1000 + FRAME);
    assert_eq!(events(&mut mcu, [TXDRDY, RXTO]), [1, 0]);
    until(&mut mcu, 1000 + 3 * BIT + 4 * FRAME);
    assert_eq!(events(&mut mcu, [TXDRDY, RXTO]), [0, 1]);
    assert!(mcu.try_set(UARTE0 + TXD, 1).is_err());
}

/// The UART's shortcuts from CTS (section 6.33.10), which UARTE1 has not.
#[test]
fn cts_can_start_and_stop_the_uarts_receiver() {
    let mut mcu = enabled(UARTE0, UART, HWFC);
    mcu.set(UARTE0 + SHORTS, 3 << 3);
    let line = bench(&mut mcu, "P0.08");
    let cts = bench(&mut mcu, "P0.07");
    mcu.sim.drive(line, Drive::High);
    mcu.sim.drive(cts, Drive::Low);
    until(&mut mcu, 2000);
    bytes_send(&mut mcu, line, 2000, &[1]);
    until(&mut mcu, 3000);
    assert_eq!(mcu.get(UARTE0 + RXD), 1);
    mcu.sim.drive(cts, Drive::High);
    skip(&mut mcu, 5 * FRAME);
    assert_eq!(events(&mut mcu, [RXTO]), [1]);
    let text = why(enabled(UARTE1, UARTE, 0).try_set(UARTE1 + SHORTS, 1 << 3));
    assert!(text.contains("a write of 1 to a reserved bit of SHORTS"), "{text}");
}

/// A disabled UART gives the pins back to the GPIO.
#[test]
fn the_pins_are_the_uarts_while_it_is_enabled() {
    let mut mcu = uarte(0);
    assert_eq!(level(&mcu, "P0.06"), Level::High);
    let text = why(mcu.try_set(UARTE0 + PSEL_TXD, 9));
    assert!(text.contains("a write of a PSEL register of an enabled UART"), "{text}");
    let mut mcu = uarte(0);
    mcu.set(UARTE0 + ENABLE, 0);
    mcu.set(UARTE0 + PSEL_TXD, 9);
    mcu.set(P0 + 0x518, 1 << 6);
    assert_eq!(level(&mcu, "P0.06"), Level::Low);
}

/// "Only one peripheral can be assigned to drive a particular GPIO pin at a
/// time. Failing to do so may result in unpredictable behavior" (section
/// 6.34.8).
#[test]
fn two_peripherals_that_drive_a_pin_are_a_fault() {
    let mut mcu = uarte(0);
    mcu.set(UARTE1 + PSEL_TXD, 6);
    let text = why(mcu.try_set(UARTE1 + ENABLE, UARTE));
    assert!(text.contains("UARTE1: a pin that another peripheral uses"), "{text}");
}

#[test]
fn what_the_document_does_not_allow_is_a_fault() {
    let undefined = |registers: &[(u32, u32)], what: &str| {
        let mut mcu = uarte(0);
        let (&(last, value), first) = registers.split_last().unwrap();
        for &(register, value) in first {
            mcu.set(UARTE0 + register, value);
        }
        let text = why(mcu.try_set(UARTE0 + last, value));
        assert!(text.contains(what), "{text}");
    };
    undefined(&[(ENABLE, 0), (STARTTX, 1)], "a task of a UART that is not enabled");
    undefined(&[(SUSPEND, 1)], "a task of the UART while it is the UARTE");
    undefined(&[(STARTTX, 1), (STARTTX, 1)], "STARTTX before the last buffer's ENDTX");
    undefined(&[(STARTRX, 1), (STARTRX, 1)], "STARTRX before the last buffer's ENDRX");
    undefined(&[(STARTRX, 1), (FLUSHRX, 1)], "FLUSHRX before RXTO");
    undefined(&[(STOPRX, 1), (ENABLE, 0)], "disabling a UART that has not stopped");
    undefined(&[(STARTTX, 1), (BAUDRATE, BAUD_1M)], "a change of BAUDRATE or CONFIG");
    undefined(&[(ENABLE, 1)], "a reserved value of ENABLE");
    undefined(&[(BAUDRATE, 0x1000)], "a BAUDRATE that the document has no rate for");
    undefined(&[(CONFIG, 1 << 1)], "a reserved value of CONFIG");
    undefined(&[(TXD_MAXCNT, 0x1_0000)], "a MAXCNT above 0xFFFF");
    let last = 0x2003_FFFF;
    undefined(
        &[(TXD_PTR, last), (TXD_MAXCNT, 2), (STARTTX, 1)],
        "an EasyDMA buffer outside the RAM",
    );
    // The flash.
    undefined(&[(TXD_MAXCNT, 1), (STARTTX, 1)], "an EasyDMA buffer outside the RAM");
}

/// PIN_CNF has the input buffer disconnected after reset. The document does not
/// say whether the UARTE needs it. On an nRF52840-QIAA-D it received without.
#[test]
fn a_byte_without_the_input_buffer_is_received_and_a_finding() {
    let (mut mcu, line) = receiving(0, 1);
    mcu.set(P0 + 0x700 + 4 * 8, 1 << 1);
    let end = bytes_send(&mut mcu, line, 2000, &[1]);
    mcu.sim.allow(FindingKind::Undocumented);
    until(&mut mcu, end);
    assert_eq!((events(&mut mcu, [ENDRX]), word(&mcu, RAM)), ([1], 1));
    assert_eq!(mcu.sim.findings()[0].by, "the RXD of a UART without its input buffer");
}

#[test]
fn a_reset_stops_the_uart() {
    let (mut mcu, _) = receiving(0, 1);
    send(&mut mcu, UARTE0, [0; 4], 4);
    skip(&mut mcu, 2 * BIT);
    assert_eq!(level(&mcu, "P0.06"), Level::Low);
    mcu.reset(Reset::Software).unwrap();
    skip(&mut mcu, 10 * FRAME);
    assert_ne!(level(&mcu, "P0.06"), Level::Low);
    assert_eq!(mcu.get(UARTE0 + PSEL_TXD), u32::MAX);
    assert_eq!(events(&mut mcu, [TXDRDY, ENDTX]), [0, 0]);
}
