//! The LIN and UART controller of the ATtiny167: chapter 15 of DS40002167A.
//!
//! The chip runs NOPs, so that each step is a cycle, while the bench writes its
//! registers. A bit lasts 32 cycles: LBT is 32 and LDIV 0, unless a test says
//! otherwise.

use std::collections::VecDeque;

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Fault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::attiny167::{PART, Standalone, device};
use crate::testing::{Board, build_for, in_peripheral, in_u1};

const DDRA: u16 = 0x21;
const PORTA: u16 = 0x22;
const PRR: u16 = 0x64;

const BIT: u64 = 32;

// LINCR as the tests write it.
const ON: u8 = LENA;
const TX_HEADER: u8 = LENA | 0b001;
const RX_RESPONSE: u8 = LENA | 0b010;
const TX_RESPONSE: u8 = LENA | 0b011;
const UART_OFF: u8 = LENA | UART;
const RECEIVER: u8 = LENA | UART | UART_RX;
const SENDER: u8 = LENA | UART | UART_TX;
const DUPLEX: u8 = LENA | UART | UART_RX | UART_TX;

/// An identifier, and the same with its parity bits, of which LP1 is 1.
const ID: u8 = 0x23;
const PID: u8 = 0xA3;

/// The chip and the rest of a LIN bus, which is low while the bench or, if it
/// is wired up, TXD is.
struct Bus {
    mcu: Standalone,
    rxd: DriverId,
    txd: NetId,
    /// Whether RXD has what the chip sends on TXD.
    is_wired: bool,
    /// The levels that the bench puts on the bus from each cycle on.
    bench: VecDeque<(u64, bool)>,
    bench_high: bool,
    high: bool,
    /// The level of TXD after each step.
    sent: Vec<(u64, bool)>,
}

impl Bus {
    fn new() -> Bus {
        let board = Board::new(device()).unprogram("CKDIV8").skip_start_up();
        let mut mcu = build_for(board, |a: &mut Asm| {
            // sei
            a.word(0x9478);
            for _ in 0..8_000 {
                a.nop();
            }
            // jmp 1, as rarely as the flash allows.
            a.word(0x940C).word(1);
        });
        let pad = mcu.pad("PA0").unwrap();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let rxd = mcu.nets_mut().driver_add(pad, bench, Electrical::PLACEHOLDER);
        mcu.drive(rxd, Drive::High);
        let txd = mcu.pad("PA1").unwrap();
        let sent = Vec::new();
        let bench = VecDeque::new();
        let mut bus =
            Bus { mcu, rxd, txd, is_wired: true, bench, bench_high: true, high: true, sent };
        bus.run(4);
        bus
    }

    /// A bus with LINCR as given.
    fn with(lincr: u8) -> Bus {
        let mut bus = Bus::new();
        bus.set(LINCR, lincr);
        bus.run(4);
        bus
    }

    fn set(&mut self, addr: u16, value: u8) {
        self.try_set(addr, value).unwrap();
    }

    fn try_set(&mut self, addr: u16, value: u8) -> Result<(), Fault> {
        self.mcu.write(u32::from(addr), Size::Byte, u32::from(value))
    }

    fn get(&mut self, addr: u16) -> u8 {
        self.mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
    }

    fn now(&self) -> u64 {
        self.mcu.cycles()
    }

    fn step(&mut self) -> Result<(), Fault> {
        self.mcu.step()?;
        let now = self.now();
        while let Some((_, high)) = self.bench.pop_front_if(|&mut (cycle, _)| cycle <= now) {
            self.bench_high = high;
        }
        let sent = self.mcu.nets().level(self.txd) != Level::Low;
        self.sent.push((now, sent));
        let high = self.bench_high && (sent || !self.is_wired);
        if high != self.high {
            self.high = high;
            self.mcu.drive(self.rxd, if high { Drive::High } else { Drive::Low });
        }
        Ok(())
    }

    fn run(&mut self, cycles: u64) {
        let end = self.now() + cycles;
        while self.now() < end {
            self.step().unwrap();
        }
    }

    /// The fault within so many cycles.
    fn fault(&mut self, cycles: u64) -> Fault {
        let end = self.now() + cycles;
        while self.now() < end {
            if let Err(fault) = self.step() {
                return fault;
            }
        }
        panic!("no fault in {cycles} cycles")
    }

    /// Step until LINSIR has one of the flags. Returns the cycle.
    fn until(&mut self, flags: u8) -> u64 {
        for _ in 0..40_000 {
            if self.get(LINSIR) & flags != 0 {
                return self.now();
            }
            self.step().unwrap();
        }
        panic!("LINSIR is {:#010b}, LINERR {:#010b}", self.get(LINSIR), self.get(LINERR))
    }

    /// Have the bench put levels on the bus, each for so many cycles, after
    /// what it has yet to send. Returns the cycle at which they start.
    fn wave(&mut self, levels: impl IntoIterator<Item = (bool, u64)>) -> u64 {
        let start = self.bench.back().map_or(self.now(), |&(cycle, _)| cycle).max(self.now()) + 1;
        let mut cycle = start;
        for (high, cycles) in levels {
            self.bench.push_back((cycle, high));
            cycle += cycles;
        }
        self.bench.push_back((cycle, true));
        start
    }

    /// Have the bench send a frame with these bits after its start bit.
    fn bits(&mut self, bits: impl IntoIterator<Item = bool>, bit: u64) -> u64 {
        self.wave(std::iter::once(false).chain(bits).map(|high| (high, bit)))
    }

    fn byte(&mut self, byte: u8) -> u64 {
        self.bits(frame(byte), BIT)
    }

    fn header(&mut self, pid: u8, bit: u64) -> u64 {
        let start = self.wave([(false, 13 * bit), (true, bit)]);
        self.bits(frame(SYNCH), bit);
        self.bits(frame(pid), bit);
        start
    }

    /// Receive a header from the bench, whose flag is cleared.
    fn headed(&mut self, pid: u8) -> u64 {
        let start = self.header(pid, BIT);
        self.until(LIDOK);
        self.set(LINSIR, LIDOK);
        start
    }

    /// What the chip has sent from the cycle `start` on, as the level in the
    /// middle of each of `count` bits.
    fn sent(&self, start: u64, count: u64) -> Vec<bool> {
        let level = |cycle| self.sent.iter().find(|&&(at, _)| at >= cycle).expect("has run").1;
        (0..count).map(|n| level(start + n * BIT + BIT / 2)).collect()
    }
}

/// The bits of a frame without parity after its start bit.
fn frame(byte: u8) -> impl Iterator<Item = bool> {
    (0..8).map(move |n| byte >> n & 1 != 0).chain([true])
}

/// The bits of whole frames, back to back.
fn frames(bytes: &[u8]) -> Vec<bool> {
    bytes.iter().flat_map(|&byte| std::iter::once(false).chain(frame(byte))).collect()
}

fn undefined(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("LIN", PeripheralFault::Undefined { what }))
}

// ---- UART ----

/// Table 15-3: 8 bits, even, odd or no parity, and 1 stop bit. Section
/// 15.4.7.3: LTXOK "will rise at the end of the serial transmission", and
/// section 15.5.5.2: "During the byte transmission, the busy signal is set".
#[test]
fn a_byte_goes_out_with_the_parity_that_lconf_selects() {
    for (lconf, byte, parity) in [
        (0, 0x35, None),
        (EVEN_PARITY, 0x35, Some(false)),
        (EVEN_PARITY, 0x34, Some(true)),
        (ODD_PARITY, 0x35, Some(true)),
        (ODD_PARITY, 0x34, Some(false)),
    ] {
        let mut bus = Bus::with(SENDER | lconf);
        let start = bus.now();
        bus.set(LINDAT, byte);
        assert_eq!(bus.get(LINSIR), LBUSY);
        let bits = 10 + u64::from(parity.is_some());
        bus.run(bits * BIT - 2);
        assert_eq!(bus.get(LINSIR), LBUSY);
        bus.run(4);
        assert_eq!(bus.get(LINSIR), LTXOK);
        let data = (0..8).map(|n| byte >> n & 1 != 0);
        let expected = std::iter::once(false).chain(data).chain(parity).chain([true]);
        assert_eq!(bus.sent(start, bits), Vec::from_iter(expected), "{lconf:#x} {byte:#x}");
    }
}

/// Section 15.4.7.3: LTXOK is cleared as LINDAT is written. Section 15.6.2:
/// "The user clears this bit by writing 1".
#[test]
fn ltxok_is_cleared_by_a_1_and_by_the_next_byte() {
    let mut bus = Bus::with(SENDER);
    bus.set(LINDAT, 1);
    bus.until(LTXOK);
    bus.set(LINSIR, !LTXOK);
    assert_eq!(bus.get(LINSIR), LTXOK);
    bus.set(LINSIR, LTXOK);
    assert_eq!(bus.get(LINSIR), 0);
    bus.set(LINDAT, 2);
    bus.until(LTXOK);
    bus.set(LINDAT, 3);
    assert_eq!(bus.get(LINSIR), LBUSY);
}

/// Section 15.5.6.1: BAUD = fclkI/O / (LBT x (LDIV + 1)).
#[test]
fn a_bit_lasts_lbt_times_ldiv_plus_1_cycles() {
    for (lbt, ldiv) in [(8, 0_u16), (63, 0), (32, 5), (8, 0x102)] {
        let mut bus = Bus::new();
        bus.set(LINBTR, LDISR | lbt);
        bus.set(LINBRRH, (ldiv >> 8) as u8);
        bus.set(LINBRRL, ldiv as u8);
        bus.set(LINCR, SENDER);
        let start = bus.now();
        bus.set(LINDAT, 0);
        let end = bus.until(LTXOK);
        let cycles = 10 * u64::from(lbt) * (u64::from(ldiv) + 1);
        assert!((cycles..=cycles + 2).contains(&(end - start)), "{lbt} {ldiv}: {}", end - start);
    }
}

/// Section 15.4.7.2: LRXOK warns of a character, and reading LINDAT clears it.
#[test]
fn a_byte_comes_in_with_the_parity_that_lconf_selects() {
    for (lconf, byte, parity) in [
        (0, 0xA7, None),
        (EVEN_PARITY, 0xA7, Some(true)),
        (EVEN_PARITY, 0xA5, Some(false)),
        (ODD_PARITY, 0xA7, Some(false)),
        (ODD_PARITY, 0xA5, Some(true)),
    ] {
        let mut bus = Bus::with(RECEIVER | lconf);
        let data = (0..8).map(|n| byte >> n & 1 != 0);
        let start = bus.bits(data.chain(parity).chain([true]), BIT);
        let end = bus.until(LRXOK);
        // In the middle of the stop bit.
        let stop = 9 * BIT + if parity.is_some() { BIT } else { 0 };
        assert!((stop..stop + BIT).contains(&(end - start)), "{}", end - start);
        // Section 15.5.5.2: not busy while it receives.
        assert_eq!(bus.get(LINSIR), LRXOK);
        assert_eq!(bus.get(LINDAT), byte, "{lconf:#x}");
        assert_eq!(bus.get(LINSIR), 0);
    }
}

/// The datasheet names no flag for a wrong parity bit in UART mode.
#[test]
fn a_wrong_parity_bit_faults() {
    let mut bus = Bus::with(RECEIVER | EVEN_PARITY);
    bus.bits((0..8).map(|_| false).chain([true, true]), BIT);
    let what = "a byte with a wrong parity bit in the LIN controller's UART mode";
    assert_eq!(bus.fault(12 * BIT), undefined(what));
}

/// Section 15.4.7.2: a new character "will overwrite the second one already
/// recorded", with the overrun error. Section 15.6.2: LERR "is also cleared by
/// reading LINDAT".
#[test]
fn a_byte_that_is_not_read_is_overwritten() {
    let mut bus = Bus::with(RECEIVER);
    bus.byte(0x11);
    bus.byte(0x22);
    bus.until(LERR);
    assert_eq!(bus.get(LINERR), LOVERR);
    assert_eq!(bus.get(LINDAT), 0x22);
    assert_eq!((bus.get(LINSIR), bus.get(LINERR)), (0, 0));
    // "The user [...] directly can clear the flag."
    bus.byte(0x33);
    bus.until(LRXOK);
    bus.set(LINSIR, LRXOK);
    bus.byte(0x44);
    bus.until(LRXOK);
    assert_eq!((bus.get(LINERR), bus.get(LINDAT)), (0, 0x44));
}

/// Section 15.4.7.2: "A FERR error in LINERR register will be set in case of
/// framing error".
#[test]
fn a_low_stop_bit_is_a_framing_error() {
    let mut bus = Bus::with(RECEIVER);
    bus.bits([false; 9], BIT);
    bus.until(LERR);
    assert_eq!(bus.get(LINERR), LFERR);
    assert_eq!(bus.get(LINCR), RECEIVER, "the receiver stays on");
}

/// Section 15.5.6.1: "in reception a majority vote on three samplings is made".
#[test]
fn a_spike_of_one_sample_does_not_count() {
    let mut bus = Bus::with(RECEIVER);
    let mut wave = vec![(false, BIT)];
    for _ in 0..8 {
        wave.extend([(true, BIT / 2 - 1), (false, 1), (true, BIT / 2)]);
    }
    bus.wave(wave);
    bus.until(LRXOK);
    assert_eq!(bus.get(LINDAT), 0xFF);
    let mut wave = vec![(false, BIT)];
    for _ in 0..8 {
        wave.extend([(false, BIT / 2 - 1), (true, 1), (false, BIT / 2)]);
    }
    bus.wave(wave);
    bus.until(LRXOK);
    assert_eq!(bus.get(LINDAT), 0);
    // Too short for a start bit.
    bus.run(BIT);
    bus.wave([(false, BIT / 4)]);
    bus.run(12 * BIT);
    assert_eq!(bus.get(LINSIR), 0);
    bus.set(LINBRRL, 1);
}

/// The model takes the three samples around the middle of a bit.
#[test]
fn a_bit_is_sampled_in_its_middle() {
    let mut bus = Bus::with(RECEIVER);
    let middle = |high: bool| [(!high, BIT / 2 - 1), (high, 3), (!high, BIT / 2 - 2)];
    let mut wave = vec![(false, BIT)];
    wave.extend((0..8).flat_map(|n| middle(0x6A >> n & 1 != 0)));
    bus.wave(wave);
    bus.until(LRXOK);
    assert_eq!((bus.get(LINERR), bus.get(LINDAT)), (0, 0x6A));
}

/// Section 15.4.5: turning it off "is taken into account immediately".
#[test]
fn a_receiver_that_is_turned_off_drops_its_byte() {
    for (on, off) in [(RECEIVER, 0), (RECEIVER, ON), (DUPLEX, SENDER)] {
        let mut bus = Bus::with(on);
        bus.byte(0);
        bus.run(2 * BIT);
        bus.set(LINCR, off);
        bus.set(LINBRRL, 1);
        bus.set(LINBRRL, 0);
        bus.run(12 * BIT);
        assert_eq!(bus.get(LINSIR), 0, "{off:#x}");
    }
}

/// Section 15.4.7: Rx Byte, Tx Byte and Full Duplex.
#[test]
fn a_byte_goes_out_as_another_comes_in() {
    let mut bus = Bus::with(DUPLEX);
    bus.is_wired = false;
    let start = bus.now();
    bus.set(LINDAT, 0x96);
    bus.byte(0x3A);
    bus.until(LTXOK);
    assert_eq!(bus.sent(start, 10), frames(&[0x96]));
    assert_eq!(bus.get(LINSIR), LTXOK | LRXOK);
    assert_eq!(bus.get(LINDAT), 0x3A);
}

/// Section 15.4.7: with Byte Transfer "both Rx and Tx services are disabled".
#[test]
fn a_service_that_is_off_does_nothing() {
    for lincr in [UART_OFF, SENDER] {
        let mut bus = Bus::with(lincr);
        bus.byte(0x3A);
        bus.run(12 * BIT);
        assert_eq!(bus.get(LINSIR), 0, "{lincr:#x}");
    }
    for lincr in [UART_OFF, RECEIVER] {
        let what = "writing LINDAT in UART mode without the transmitter on (LINCR)";
        assert_eq!(Bus::with(lincr).try_set(LINDAT, 1), Err(undefined(what)), "{lincr:#x}");
    }
}

/// Figure 15-6: in listening mode the receiver has what is sent, and TXD is
/// high.
#[test]
fn listening_mode_loops_the_transmitter_back() {
    let mut bus = Bus::with(DUPLEX | LISTENING);
    let start = bus.now();
    bus.set(LINDAT, 0x5C);
    bus.until(LTXOK);
    assert_eq!(bus.sent(start, 10), [true; 10]);
    assert_eq!(bus.get(LINDAT), 0x5C);
    // RXD is still seen.
    bus.byte(0x71);
    bus.until(LRXOK);
    assert_eq!(bus.get(LINDAT), 0x71);
}

/// Section 15.5.5.2: a transmission locks LINDAT, and LINCR but for LCMD, LENA
/// and LSWRES.
#[test]
fn a_transmission_locks_lindat_and_lincr() {
    let mut bus = Bus::with(SENDER);
    let start = bus.now();
    bus.set(LINDAT, 0x96);
    bus.run(BIT);
    bus.set(LINDAT, 0);
    bus.set(LINCR, DUPLEX | LIN13 | EVEN_PARITY);
    assert_eq!(bus.get(LINCR), DUPLEX);
    bus.until(LTXOK);
    assert_eq!(bus.sent(start, 10), frames(&[0x96]));
}

/// Section 15.5.7.6: "The UART mode forces LRXDL and LTXDL to 0 and disables
/// the writing in LINDLR register".
#[test]
fn lindlr_is_0_in_uart_mode() {
    let mut bus = Bus::with(ON);
    bus.set(LINDLR, 0x34);
    assert_eq!(bus.get(LINDLR), 0x34);
    bus.set(LINCR, UART_OFF);
    assert_eq!(bus.get(LINDLR), 0);
    bus.set(LINDLR, 0x34);
    assert_eq!(bus.get(LINDLR), 0);
}

#[test]
fn a_change_of_the_timing_or_format_during_a_byte_faults() {
    let baud = "changing the LIN controller's baud rate while it sends or receives (LINBRR)";
    let mut bus = Bus::with(SENDER);
    bus.set(LINDAT, 0);
    bus.set(LINBRRL, 0);
    assert_eq!(bus.try_set(LINBRRL, 1), Err(undefined(baud)));

    let mut bus = Bus::with(RECEIVER);
    bus.byte(0);
    bus.run(2 * BIT);
    assert_eq!(bus.try_set(LINBRRH, 1), Err(undefined(baud)));
    let what = "changing the LIN controller's UART format while it receives (LINCR LCONF)";
    let mut bus = Bus::with(RECEIVER);
    bus.byte(0);
    bus.run(2 * BIT);
    assert_eq!(bus.try_set(LINCR, RECEIVER | ODD_PARITY), Err(undefined(what)));

    let what = "turning the UART transmitter of the LIN controller off while it sends (LINCR LCMD)";
    let mut bus = Bus::with(SENDER);
    bus.set(LINDAT, 0);
    assert_eq!(bus.try_set(LINCR, RECEIVER), Err(undefined(what)));

    let what = "changing LIN13 or LCONF in LINCR with the write that ends a transfer";
    let mut bus = Bus::with(SENDER);
    bus.set(LINDAT, 0);
    assert_eq!(bus.try_set(LINCR, ON | LIN13), Err(undefined(what)));
}

// ---- registers and pins ----

/// Figure 15-8: with LENA clear, LDISR has LBT written, and without it LBT is
/// 0x20. With LENA set a write does nothing.
#[test]
fn ldisr_lets_lbt_be_written_while_the_controller_is_off() {
    let mut bus = Bus::new();
    assert_eq!(bus.get(LINBTR), 0x20);
    for (written, read) in [(LDISR | 0x15, LDISR | 0x15), (0x15, 0x20), (0xFF, LDISR | 0x3F)] {
        bus.set(LINBTR, written);
        assert_eq!(bus.get(LINBTR), read, "{written:#x}");
    }
    bus.set(LINCR, ON);
    for value in [0, LDISR | 0x15] {
        bus.set(LINBTR, value);
        assert_eq!(bus.get(LINBTR), LDISR | 0x3F);
    }
}

/// Section 15.5.6.3: "A minimum of 8 is required for LBT[5:0]".
#[test]
fn an_lbt_below_8_faults() {
    let mut bus = Bus::new();
    bus.set(LINBTR, LDISR | 8);
    let what = "a LIN bit of less than 8 samples (LINBTR LBT)";
    assert_eq!(bus.try_set(LINBTR, LDISR | 7), Err(undefined(what)));
}

/// Table 15-5: the bits that each register has.
#[test]
fn the_registers_keep_the_bits_they_have() {
    let mut bus = Bus::new();
    for (addr, reset, read) in [
        (LINCR, 0, 0x77),
        (LINSIR, 0, 0),
        (LINENIR, 0, 0x0F),
        (LINERR, 0, 0),
        (LINBTR, 0x20, 0xBF),
        (LINBRRL, 0, 0xFF),
        (LINBRRH, 0, 0x0F),
        (LINIDR, 0x80, 0xBF),
        (LINSEL, 0, 0x0F),
    ] {
        assert_eq!(bus.get(addr), reset, "{addr:#x}");
        bus.set(addr, if addr == LINCR { 0x77 } else { 0xFF });
        assert_eq!(bus.get(addr), read, "{addr:#x}");
    }
    let mut bus = Bus::new();
    bus.set(LINDLR, 0xFF);
    assert_eq!(bus.get(LINDLR), 0xFF);
}

/// Section 15.6.8: LP0 is the parity of the identifier's bits 0, 1, 2 and 4,
/// and LP1 the inverted one of its bits 1, 3, 4 and 5.
#[test]
fn linidr_has_the_parity_of_the_identifier() {
    let mut bus = Bus::new();
    for (id, pid) in [
        (0x00, 0x80),
        (0x01, 0xC1),
        (0x02, 0x42),
        (0x04, 0xC4),
        (0x08, 0x08),
        (0x10, 0x50),
        (0x20, 0x20),
        (0x3C, 0x3C),
        (0x3D, 0x7D),
        (0x3E, 0xFE),
        (0x3F, 0xBF),
    ] {
        bus.set(LINIDR, id);
        assert_eq!(bus.get(LINIDR), pid, "{id:#x}");
    }
}

/// Section 15.5.15.1: LINDX "is automatically incremented after each LINDAT
/// access if the LAINC (active low) bit is cleared", and rolls over after 7.
#[test]
fn lindat_goes_through_the_data_buffer() {
    let mut bus = Bus::with(ON);
    bus.set(LINSEL, 6);
    for value in 1..=8 {
        bus.set(LINDAT, value);
    }
    assert_eq!(bus.get(LINSEL), 6);
    let read: Vec<u8> = (0..3).map(|_| bus.get(LINDAT)).collect();
    assert_eq!((read, bus.get(LINSEL)), (vec![1, 2, 3], 1));
    bus.set(LINSEL, LAINC | 5);
    assert_eq!([bus.get(LINDAT), bus.get(LINDAT), bus.get(LINSEL)], [8, 8, LAINC | 5]);
    bus.set(LINDAT, 0x99);
    assert_eq!([bus.get(LINDAT), bus.get(LINSEL)], [0x99, LAINC | 5]);
}

/// Table 9-5: an enabled transmitter has PA1, and an enabled receiver makes PA0
/// an input that keeps its pull-up. Section 9.3.2: "When the LIN is enabled",
/// both.
#[test]
fn the_controller_takes_the_pins_of_what_is_on() {
    for (lincr, has_txd, has_rxd) in [
        (0, false, false),
        (UART & !LENA | UART_RX | UART_TX, false, false),
        (ON, true, true),
        (UART_OFF, false, false),
        (SENDER, true, false),
        (RECEIVER, false, true),
        (DUPLEX, true, true),
        // Section 15.5.4: "the RXLIN input pin is always enabled".
        (SENDER | LISTENING, true, true),
    ] {
        for lincr in [lincr, 0] {
            let mut bus = Bus::new();
            let rxd = bus.rxd;
            bus.mcu.drive(rxd, Drive::HighZ);
            bus.set(DDRA, 0b01);
            bus.set(LINCR, lincr);
            let pa0 = bus.mcu.pad("PA0").unwrap();
            bus.mcu.step().unwrap();
            let is_on = lincr != 0;
            let level = |bus: &Bus, net| bus.mcu.nets().level(net);
            let expected = if has_txd && is_on { Level::High } else { Level::Floating };
            assert_eq!(level(&bus, bus.txd), expected, "{lincr:#x}");
            let expected = if has_rxd && is_on { Level::Floating } else { Level::Low };
            assert_eq!(level(&bus, pa0), expected, "{lincr:#x}");
            bus.set(PORTA, 0b01);
            bus.mcu.step().unwrap();
            assert_eq!(level(&bus, pa0), Level::High, "{lincr:#x}");
        }
    }
}

/// Table 7-1: LIN_TC is vector 13 and LIN_ERR 14, at 0x18 and 0x1A. Figure
/// 15-13 has LIDOK, LTXOK and LRXOK request the first, each with its bit of
/// LINENIR.
#[test]
fn each_flag_requests_its_interrupt() {
    let entered = |bus: &mut Bus| {
        let pcs = (0..8).map(|_| {
            bus.step().unwrap();
            bus.mcu.cpu.pc
        });
        pcs.collect::<Vec<_>>()
    };
    for (flag, vector) in [(LIDOK, 0x18), (LTXOK, 0x18), (LRXOK, 0x18), (LERR, 0x1A)] {
        for enabled in [flag, 0x0F & !flag] {
            let mut bus = Bus::new();
            bus.run(100);
            match flag {
                LIDOK => {
                    bus.set(LINCR, TX_HEADER);
                }
                LTXOK => {
                    bus.set(LINCR, SENDER);
                    bus.set(LINDAT, 0);
                }
                _ => {
                    bus.set(LINCR, RECEIVER);
                    bus.byte(1);
                    if flag == LERR {
                        bus.byte(1);
                    }
                }
            }
            bus.until(flag);
            bus.set(LINENIR, enabled & !if flag == LERR { LRXOK } else { 0 });
            let pcs = entered(&mut bus);
            assert_eq!(pcs.contains(&vector), enabled == flag, "{flag:#x} {enabled:#x} {pcs:x?}");
        }
    }
}

/// Table 15-2: LSWRES leaves LINBRR as it is, and resets the other registers.
#[test]
fn lswres_resets_all_but_the_baud_rate() {
    let mut bus = Bus::new();
    bus.set(LINBTR, LDISR | 0x15);
    bus.set(LINBRRL, 0x34);
    bus.set(LINBRRH, 0x02);
    bus.set(LINENIR, 0x0F);
    bus.set(LINCR, ON);
    bus.set(LINDLR, 0x34);
    bus.set(LINIDR, 0x34);
    bus.set(LINDAT, 0x34);
    bus.set(LINCR, LSWRES | LIN13 | TX_HEADER);
    let registers = [LINCR, LINSIR, LINENIR, LINERR, LINBTR, LINDLR, LINIDR, LINSEL, LINDAT];
    assert_eq!(registers.map(|addr| bus.get(addr)), [0, 0, 0, 0, 0x20, 0, 0x80, 0, 0]);
    assert_eq!([bus.get(LINBRRL), bus.get(LINBRRH)], [0x34, 0x02]);
    bus.run(4);
    assert_eq!(bus.mcu.nets().level(bus.txd), Level::Floating);
}

/// Section 5.9.3: PRLIN "shuts down the LIN by stopping the clock", after which
/// it "should be re initialized".
#[test]
fn prlin_stops_the_controller() {
    let mut bus = Bus::with(SENDER);
    bus.set(LINDAT, 0);
    bus.mcu.sim.allow(FindingKind::ClockStopped);
    bus.set(PRR, 1 << 5);
    let kinds: Vec<_> = bus.mcu.sim.findings().iter().map(|finding| finding.kind).collect();
    assert_eq!(kinds, [FindingKind::ClockStopped]);
    bus.run(20 * BIT);
    bus.set(PRR, 0);
    assert_eq!(bus.get(LINSIR), LBUSY, "it stood still");
}

// ---- LIN: headers ----

/// Section 15.4.6.2: 13 dominant bits, 0x55 and "the full content of the LINIDR
/// register". Figure 15-12 has 34 bits, which leaves one for the delimiter.
/// Figure 15-7: the node is busy until LIDOK.
#[test]
fn tx_header_sends_a_break_the_synch_field_and_linidr() {
    let mut bus = Bus::with(ON);
    bus.set(LINIDR, ID);
    let start = bus.now();
    bus.set(LINCR, TX_HEADER);
    assert_eq!((bus.get(LINCR), bus.get(LINSIR)), (TX_HEADER, LBUSY));
    bus.run(34 * BIT - 2);
    assert_eq!(bus.get(LINSIR), LBUSY);
    bus.run(4);
    assert_eq!((bus.get(LINCR), bus.get(LINSIR)), (ON, LIDOK));
    let mut expected = vec![false; 13];
    expected.push(true);
    expected.extend(frames(&[SYNCH, PID]));
    assert_eq!(bus.sent(start, 34), expected);
}

/// Section 15.4.6.1 and figure 15-7: a node with no command receives a header,
/// and is not busy.
#[test]
fn a_header_from_the_bus_has_its_identifier_in_linidr() {
    let mut bus = Bus::with(ON);
    let start = bus.header(PID, BIT);
    bus.run(33 * BIT);
    assert_eq!(bus.get(LINSIR), 0);
    let end = bus.until(LIDOK);
    assert!((33 * BIT..34 * BIT).contains(&(end - start)));
    assert_eq!((bus.get(LINIDR), bus.get(LINSIR), bus.get(LINERR)), (PID, LIDOK, 0));
}

/// Table 15-4: LIDST after headers with the identifiers 0x3C to 0x3F.
#[test]
fn lidst_tells_the_identifiers_from_0x3c_on() {
    let mut bus = Bus::with(ON);
    for (pid, status) in [(0x3C, 0b100), (0x7D, 0b101), (0xFE, 0b110), (0xBF, 0b111), (PID, 0b000)]
    {
        bus.headed(pid);
        assert_eq!(bus.get(LINSIR) >> 5, status, "{pid:#x}");
    }
}

/// Section 15.5.6.2: "If the BREAK size is not in the range (10.5 bits min., 28
/// bits max. [...]), the BREAK is refused".
#[test]
fn a_break_has_10_5_to_28_bits() {
    for (halves, is_taken) in [(20, false), (22, true), (55, true), (57, false)] {
        let mut bus = Bus::with(ON);
        bus.wave([(false, halves * BIT / 2), (true, 2 * BIT)]);
        bus.byte(SYNCH);
        bus.byte(PID);
        bus.run(60 * BIT);
        let expected = if is_taken { LIDOK } else { 0 };
        assert_eq!(bus.get(LINSIR), expected, "{halves} half bits");
    }
}

/// Section 15.5.6.2: the synch field sets LBT, "a clock deviation of ± 20%" is
/// tolerated, and LBT is 32 again after the response.
#[test]
fn the_synch_field_sets_lbt() {
    for bit in [26, 29, 32, 35, 38] {
        let mut bus = Bus::with(ON);
        bus.header(PID, bit);
        bus.until(LIDOK);
        assert_eq!((bus.get(LINIDR), bus.get(LINBTR)), (PID, bit as u8));
        bus.set(LINDLR, 0x01);
        bus.set(LINCR, RX_RESPONSE);
        bus.bits(frame(0x10), bit);
        bus.bits(frame(!(PID.wrapping_add(0x10))), bit);
        assert_eq!(bus.get(LINBTR), bit as u8);
        bus.until(LRXOK | LERR);
        assert_eq!((bus.get(LINERR), bus.get(LINBTR)), (0, 32));
    }
    // It is so for the next header as well if there was no response.
    let mut bus = Bus::with(ON);
    for bit in [26, 38] {
        bus.header(PID, bit);
        bus.until(LIDOK | LERR);
        assert_eq!((bus.get(LINSIR), bus.get(LINBTR)), (LIDOK, bit as u8));
        bus.set(LINSIR, LIDOK);
    }
    // With a prescaler LBT is rounded.
    let mut bus = Bus::new();
    bus.set(LINBRRL, 3);
    bus.set(LINCR, ON);
    bus.header(PID, 4 * 30 + 3);
    bus.until(LIDOK);
    assert_eq!(bus.get(LINBTR), 31);
}

/// Section 15.5.9: LSERR is for "the edges of the SYNCH field outside the given
/// tolerance".
#[test]
fn a_synch_field_out_of_tolerance_is_an_error() {
    for bit in [25, 39] {
        let mut bus = Bus::with(ON);
        bus.wave([(false, 13 * BIT), (true, BIT)]);
        bus.bits(frame(SYNCH), bit);
        bus.until(LERR);
        assert_eq!((bus.get(LINERR), bus.get(LINBTR)), (LSERR, 32), "{bit}");
        assert_eq!(bus.get(LINSIR), LERR);
    }
    // A dominant stop bit.
    for linbtr in [0, LDISR | 32] {
        let mut bus = Bus::new();
        bus.set(LINBTR, linbtr);
        bus.set(LINCR, ON);
        bus.wave([(false, 13 * BIT), (true, BIT)]);
        bus.bits(frame(SYNCH).take(8).chain([false, false]), BIT);
        bus.until(LERR);
        assert_eq!(bus.get(LINERR), LFERR, "{linbtr:#x}");
    }
    // Another byte.
    let mut bus = Bus::with(ON);
    bus.wave([(false, 13 * BIT), (true, BIT)]);
    bus.byte(0x54);
    bus.until(LERR);
    assert_eq!(bus.get(LINERR), LSERR);
}

/// The bus may be low as the controller is turned on.
#[test]
fn a_break_may_begin_before_the_controller_is_on() {
    let mut bus = Bus::new();
    bus.run(40 * BIT);
    bus.header(PID, BIT);
    bus.run(2 * BIT);
    bus.set(LINCR, ON);
    bus.until(LIDOK);
    assert_eq!(bus.get(LINIDR), PID);
}

/// Section 15.5.6.3: LDISR disables "the re-synchronization".
#[test]
fn ldisr_keeps_lbt_through_a_header() {
    let mut bus = Bus::new();
    bus.set(LINBTR, LDISR | 32);
    bus.set(LINCR, ON);
    bus.header(PID, 33);
    bus.until(LIDOK);
    assert_eq!((bus.get(LINIDR), bus.get(LINBTR)), (PID, LDISR | 32));
    bus.set(LINSIR, LIDOK);
    bus.wave([(false, 13 * BIT), (true, BIT)]);
    bus.byte(0x54);
    bus.until(LERR);
    assert_eq!(bus.get(LINERR), LSERR);
}

/// Section 15.5.9: LPERR is for parity bits that do not match the identifier,
/// which the application may go on with. LFERR is for a dominant stop bit.
#[test]
fn an_identifier_is_checked() {
    let mut bus = Bus::with(ON);
    bus.header(PID ^ 0x80, BIT - 4);
    bus.until(LERR);
    assert_eq!((bus.get(LINERR), bus.get(LINSIR)), (LPERR, LERR));
    assert_eq!(bus.get(LINBTR), 28, "for the response");
    assert_eq!(bus.get(LINIDR), PID);
    bus.set(LINSIR, LERR);
    assert_eq!((bus.get(LINERR), bus.get(LINSIR)), (0, 0));
    bus.set(LINCR, TX_RESPONSE);
    bus.until(LTXOK);

    let mut bus = Bus::with(ON);
    bus.wave([(false, 13 * BIT), (true, BIT)]);
    bus.byte(SYNCH);
    bus.bits([false; 9], BIT);
    bus.until(LERR);
    assert_eq!((bus.get(LINERR), bus.get(LINSIR)), (LFERR, LERR));
}

/// Section 15.6.8: the data length code of LIN 1.3, which LINDLR has "before
/// generating LIDOK" (section 15.5.8), after a header either way.
#[test]
fn a_lin_1_3_header_has_the_length_of_the_response() {
    for (id, lengths) in [(0x00, 0x22), (0x10, 0x22), (0x20, 0x44), (0x30, 0x88)] {
        let mut bus = Bus::with(ON | LIN13);
        bus.set(LINIDR, id);
        let pid = bus.get(LINIDR);
        bus.set(LINCR, TX_HEADER | LIN13);
        bus.until(LIDOK);
        assert_eq!(bus.get(LINDLR), lengths, "{id:#x}");

        let mut bus = Bus::with(ON | LIN13);
        bus.headed(pid);
        assert_eq!(bus.get(LINDLR), lengths, "{id:#x}");
        let mut bus = Bus::with(ON);
        bus.headed(pid);
        assert_eq!(bus.get(LINDLR), 0, "LIN 2.1");
    }
}

// ---- LIN: responses ----

/// Data with a classic checksum worked out by hand: 0x4A + 0x55 is 0x9F, with
/// 0x93 it is 0x132, so 0x33 with the carry, and with 0xE5 0x118, so 0x19,
/// whose inverse is 0xE6.
const EXAMPLE: [u8; 4] = [0x4A, 0x55, 0x93, 0xE5];
const EXAMPLE_CHECKSUM: u8 = 0xE6;
const EXAMPLE_ID: u8 = 0x0A;

/// Figure 15-9: LRXDL stays and LTXDL counts the bytes received, up to LRXOK
/// after the checksum. Section 15.5.12 has the checksums.
#[test]
fn rx_response_receives_the_data_and_checks_the_checksum() {
    for (lin13, pid, data) in [(LIN13, PID, &EXAMPLE[..]), (0, 0xCA, &EXAMPLE[1..])] {
        let sum = if lin13 == 0 { checksum(&[&[pid], data].concat()) } else { checksum(data) };
        if lin13 != 0 {
            assert_eq!(sum, EXAMPLE_CHECKSUM);
        }
        let length = data.len() as u8;
        for wrong in [false, true] {
            let mut bus = Bus::with(ON | lin13);
            bus.headed(pid);
            bus.set(LINDLR, 0x70 | length);
            bus.set(LINCR, RX_RESPONSE | lin13);
            assert_eq!((bus.get(LINCR), bus.get(LINDLR)), (RX_RESPONSE | lin13, length));
            assert_eq!(bus.get(LINSIR), LBUSY);
            for (n, &byte) in data.iter().enumerate() {
                bus.byte(byte);
                bus.run(10 * BIT + 2);
                assert_eq!(bus.get(LINDLR), (n as u8 + 1) << 4 | length);
                assert_eq!(bus.get(LINSIR), LBUSY);
            }
            bus.byte(sum ^ u8::from(wrong));
            bus.run(10 * BIT + 2);
            let expected = if wrong { (LERR, LCERR) } else { (LRXOK, 0) };
            assert_eq!((bus.get(LINSIR), bus.get(LINERR)), expected);
            assert_eq!(bus.get(LINCR), ON | lin13);
            assert_eq!(bus.get(LINDLR), length << 4 | length);
            let read: Vec<u8> = data.iter().map(|_| bus.get(LINDAT)).collect();
            assert_eq!(read, data);
        }
    }
}

fn checksum(bytes: &[u8]) -> u8 {
    let sum: u32 = bytes.iter().copied().map(u32::from).sum();
    // The carries go around.
    let sum = (sum & 0xFF) + (sum >> 8);
    !((sum & 0xFF) + (sum >> 8)) as u8
}

/// Figure 15-10: LTXDL stays and LRXDL counts the bytes sent, up to LTXOK after
/// the checksum.
#[test]
fn tx_response_sends_the_data_and_the_checksum() {
    for (lin13, id, data) in [(LIN13, ID, &EXAMPLE[..]), (0, EXAMPLE_ID, &EXAMPLE[1..])] {
        let mut bus = Bus::with(ON | lin13);
        bus.set(LINIDR, id);
        let pid = bus.get(LINIDR);
        bus.set(LINCR, TX_HEADER | lin13);
        bus.until(LIDOK);
        bus.set(LINSIR, LIDOK);
        let length = data.len() as u8;
        bus.set(LINDLR, length << 4 | 7);
        for &byte in data {
            bus.set(LINDAT, byte);
        }
        let start = bus.now();
        bus.set(LINCR, TX_RESPONSE | lin13);
        for n in 0..=length {
            assert_eq!(bus.get(LINDLR), length << 4 | n);
            assert_eq!(bus.get(LINSIR), LBUSY);
            bus.run(10 * BIT + u64::from(n == 0));
        }
        bus.run(2);
        assert_eq!((bus.get(LINSIR), bus.get(LINERR), bus.get(LINCR)), (LTXOK, 0, ON | lin13));
        let sum = if lin13 == 0 { checksum(&[&[pid], data].concat()) } else { EXAMPLE_CHECKSUM };
        let bits = 10 * (u64::from(length) + 1);
        assert_eq!(bus.sent(start, bits), frames(&[data, &[sum]].concat()));
    }
}

/// Section 15.5.7.1: "If LTXDL[3:0]=0 only the CHECKSUM will be sent", and a
/// length above 8 is forced to 8.
#[test]
fn a_response_has_0_to_8_bytes() {
    let mut bus = Bus::with(ON);
    bus.headed(PID);
    let start = bus.now();
    bus.set(LINCR, TX_RESPONSE);
    bus.until(LTXOK);
    assert_eq!(bus.sent(start, 10), frames(&[!PID]));

    bus.headed(PID);
    bus.set(LINSIR, LTXOK);
    bus.set(LINDLR, 0xF0);
    let start = bus.now();
    bus.set(LINCR, TX_RESPONSE);
    assert_eq!(bus.get(LINDLR), 0x80);
    let end = bus.until(LTXOK);
    assert_eq!((end - start) / BIT, 90);

    bus.headed(PID);
    bus.set(LINDLR, 0x0F);
    bus.set(LINCR, RX_RESPONSE);
    assert_eq!(bus.get(LINDLR), 0x08);

    let mut bus = Bus::with(ON);
    bus.headed(PID);
    bus.set(LINCR, RX_RESPONSE);
    bus.byte(!PID);
    bus.until(LRXOK);
}

/// Table 15-3: LCONF 01 is without a checksum.
#[test]
fn a_response_may_have_no_checksum() {
    let mut bus = Bus::with(ON | NO_CHECKSUM);
    bus.headed(PID);
    bus.set(LINDLR, 0x02);
    bus.set(LINCR, RX_RESPONSE | NO_CHECKSUM);
    bus.byte(1);
    bus.byte(2);
    bus.until(LRXOK | LERR);
    assert_eq!((bus.get(LINERR), bus.get(LINDLR)), (0, 0x22));
    bus.headed(PID);
    bus.set(LINDLR, 0x10);
    let start = bus.now();
    bus.set(LINCR, TX_RESPONSE | NO_CHECKSUM);
    let end = bus.until(LTXOK);
    assert_eq!((end - start) / BIT, 10);

    bus.headed(PID);
    bus.set(LINDLR, 0);
    let what = "a LIN response without data and checksum (LINDLR, LINCR LCONF)";
    let command = bus.try_set(LINCR, TX_RESPONSE | NO_CHECKSUM);
    assert_eq!(command, Err(undefined(what)));
}

/// Section 15.4.6.3: the order for a response can be given up to the first
/// byte's stop bit.
#[test]
fn rx_response_may_come_during_the_first_byte() {
    let mut bus = Bus::with(ON);
    bus.headed(PID);
    bus.set(LINDLR, 0x01);
    bus.run(BIT);
    bus.byte(0x10);
    bus.byte(checksum(&[PID, 0x10]));
    bus.run(9 * BIT);
    bus.set(LINCR, RX_RESPONSE);
    bus.until(LRXOK | LERR);
    assert_eq!((bus.get(LINERR), bus.get(LINDAT)), (0, 0x10));
}

/// Figure 15-12: a frame may take 1.4 times 34 bits and 10 for each byte of the
/// response with its checksum. Table 15-3 and section 15.6.1: LCONF 01 and 10
/// are without the time-out.
#[test]
fn a_frame_that_takes_too_long_times_out() {
    for (lconf, times_out) in [(0, true), (NO_CHECKSUM, false), (NO_TIME_OUT, false)] {
        let mut bus = Bus::with(ON | lconf);
        let start = bus.headed(PID);
        bus.set(LINDLR, 0x02);
        bus.set(LINCR, RX_RESPONSE | lconf);
        bus.byte(1);
        // 1.4 · (34 + 30) bits are 89.6.
        bus.run(89 * BIT - (bus.now() - start));
        assert_eq!(bus.get(LINSIR), LBUSY);
        bus.run(BIT);
        let expected = if times_out { (LERR, LTOERR) } else { (LBUSY, 0) };
        assert_eq!((bus.get(LINSIR), bus.get(LINERR)), expected, "{lconf:#x}");
        assert_eq!(bus.get(LINDLR), 0x12, "the bytes so far");
    }
}

/// Section 15.5.9: LBERR is for a bit on the bus that is not the one sent.
/// Section 15.4.6.3: "the LIN bus is left to recessive state". Section
/// 15.5.7.5: the error is there at the end of the byte.
#[test]
fn a_bit_that_the_bus_does_not_have_is_an_error() {
    let mut bus = Bus::with(ON);
    bus.headed(PID);
    bus.set(LINDLR, 0x20);
    bus.set(LINDAT, 0x0F);
    let start = bus.now();
    bus.set(LINCR, TX_RESPONSE);
    // Low in place of bit 2.
    bus.run(3 * BIT);
    bus.wave([(false, BIT)]);
    bus.run(7 * BIT - 2);
    assert_eq!(bus.get(LINSIR), LBUSY);
    bus.run(4);
    assert_eq!((bus.get(LINSIR), bus.get(LINERR), bus.get(LINCR)), (LERR, LBERR, ON));
    assert_eq!(bus.get(LINDLR), 0x20);
    assert_eq!(bus.sent(start, 10), [&[false][..], &[true; 9]].concat());

    // A header on a bus that stays high.
    let mut bus = Bus::with(ON);
    bus.is_wired = false;
    let start = bus.now();
    bus.set(LINCR, TX_HEADER);
    let end = bus.until(LERR);
    assert_eq!((bus.get(LINERR), bus.get(LINCR)), (LBERR, ON));
    assert_eq!((end - start) / BIT, 14, "at the end of the break");
    assert_eq!(bus.sent(start + BIT, 13), [true; 13]);
}

/// Section 15.5.9: a dominant stop bit in a response.
#[test]
fn a_low_stop_bit_ends_a_response() {
    let mut bus = Bus::with(ON);
    bus.headed(PID);
    bus.set(LINDLR, 0x02);
    bus.set(LINCR, RX_RESPONSE);
    bus.byte(1);
    bus.bits([false; 9], BIT);
    bus.until(LERR);
    assert_eq!((bus.get(LINERR), bus.get(LINCR), bus.get(LINDLR)), (LFERR, ON, 0x12));
}

/// Section 15.5.11: a break in a response aborts it, with LFERR as it is
/// received and LBERR as it is sent, "and the processing of the new frame
/// starts".
#[test]
fn a_break_in_a_response_starts_a_new_frame() {
    for (command, lengths, error) in [(RX_RESPONSE, 0x04, LFERR), (TX_RESPONSE, 0x40, LBERR)] {
        for bits in [2, 5] {
            let mut bus = Bus::with(ON);
            bus.headed(PID);
            bus.set(LINDLR, lengths);
            bus.set(LINCR, command);
            if command == RX_RESPONSE {
                bus.bits([true; 4], BIT);
            }
            bus.run(bits * BIT);
            bus.header(0xC1, BIT);
            bus.until(LIDOK);
            assert_eq!((bus.get(LINERR), bus.get(LINIDR)), (error, 0xC1), "{command:#x}");
        }
    }
}

/// Section 15.5.5.1: an abort "is taken into account at the end of the byte".
/// Section 15.4.6.1 has it "immediately". Section 15.5.9 has it in LABORT.
#[test]
fn an_abort_ends_a_command_after_the_byte() {
    let mut bus = Bus::with(ON);
    bus.headed(PID);
    bus.set(LINDLR, 0x40);
    let start = bus.now();
    bus.set(LINCR, TX_RESPONSE);
    bus.run(12 * BIT);
    bus.set(LINCR, ON);
    assert_eq!((bus.get(LINCR), bus.get(LINSIR)), (ON, LBUSY));
    let end = bus.until(LERR);
    assert_eq!((end - start) / BIT, 20);
    assert_eq!((bus.get(LINERR), bus.get(LINSIR)), (LABORT, LERR));

    // Between two bytes that come in there is none to wait for.
    bus.set(LINSIR, LERR);
    bus.headed(PID);
    bus.set(LINDLR, 0x02);
    bus.set(LINCR, RX_RESPONSE);
    bus.set(LINCR, ON);
    assert_eq!((bus.get(LINERR), bus.get(LINSIR)), (LABORT, LERR));
    bus.set(LINSIR, LERR);

    bus.headed(PID);
    bus.set(LINCR, RX_RESPONSE);
    bus.byte(1);
    bus.run(2 * BIT);
    bus.set(LINCR, ON);
    assert_eq!(bus.get(LINSIR), LBUSY);
    bus.until(LERR);
    assert_eq!(bus.get(LINERR), LABORT);
}

/// What follows depends on which of the two sections is right.
#[test]
fn a_command_between_an_abort_and_the_end_of_the_byte_faults() {
    let what = "using the LIN controller between an abort and the end of the byte (LINCR LCMD)";
    for (addr, value) in [(LINCR, TX_HEADER), (LINIDR, 1), (LINDAT, 1)] {
        let mut bus = Bus::with(ON);
        bus.set(LINCR, TX_HEADER);
        bus.run(BIT);
        bus.set(LINCR, ON);
        assert_eq!(bus.try_set(addr, value), Err(undefined(what)), "{addr:#x}");
    }
}

/// Section 15.5.5.1: a busy controller has the registers locked, and answers
/// another command with LOVERR while "the on-going transfer is not
/// interrupted".
#[test]
fn a_busy_controller_is_locked() {
    let mut bus = Bus::with(ON);
    bus.set(LINIDR, ID);
    bus.set(LINDLR, 0x12);
    let start = bus.now();
    bus.set(LINCR, TX_HEADER);
    bus.run(4);
    for addr in [LINBRRL, LINBRRH, LINDLR, LINIDR, LINDAT] {
        bus.set(addr, 0x35);
    }
    assert_eq!([bus.get(LINBRRL), bus.get(LINBRRH)], [0, 0]);
    assert_eq!([bus.get(LINDLR), bus.get(LINIDR), bus.get(LINSEL)], [0x12, PID, 0]);
    bus.set(LINCR, TX_RESPONSE | LIN13 | LISTENING);
    assert_eq!((bus.get(LINERR), bus.get(LINCR)), (LOVERR, TX_HEADER));
    assert_eq!(bus.get(LINSIR), LBUSY | LERR);
    bus.until(LIDOK);
    assert_eq!(bus.sent(start + 24 * BIT, 10), frames(&[PID]));
    assert_eq!(bus.get(LINDAT), 0);
}

#[test]
fn a_command_out_of_place_faults() {
    let mut bus = Bus::with(ON);
    bus.set(LINCR, TX_HEADER);
    let what = "writing the LIN command that runs again (LINCR LCMD)";
    assert_eq!(bus.try_set(LINCR, TX_HEADER), Err(undefined(what)));

    let what = "a LIN response that does not follow a header (LINCR LCMD)";
    for command in [RX_RESPONSE, TX_RESPONSE] {
        assert_eq!(Bus::with(ON).try_set(LINCR, command), Err(undefined(what)));
        let mut bus = Bus::with(ON);
        bus.headed(PID);
        bus.set(LINCR, TX_RESPONSE);
        bus.until(LTXOK);
        // Nor does the time-out of the first come later.
        bus.run(80 * BIT);
        assert_eq!(bus.get(LINERR), 0);
        assert_eq!(bus.try_set(LINCR, command), Err(undefined(what)), "a second response");

        let mut bus = Bus::with(ON);
        bus.headed(PID);
        bus.header(PID, BIT);
        bus.run(20 * BIT);
        assert_eq!(bus.try_set(LINCR, command), Err(undefined(what)), "during the next header");

        let mut bus = Bus::with(ON);
        bus.headed(PID);
        bus.set(LINCR, 0);
        bus.set(LINCR, ON);
        assert_eq!(bus.try_set(LINCR, command), Err(undefined(what)), "from before LENA");
    }
}

/// Sections 15.4.5 and 15.5.5.1: clearing LENA or setting LCMD2 is "taken into
/// account immediately".
#[test]
fn turning_the_controller_off_ends_a_command_at_once() {
    for lincr in [0, UART_OFF, LSWRES] {
        let mut bus = Bus::with(ON);
        bus.set(LINCR, TX_HEADER);
        bus.run(3 * BIT);
        assert_eq!(bus.mcu.nets().level(bus.txd), Level::Low);
        bus.set(LINCR, lincr);
        assert_eq!((bus.get(LINSIR), bus.get(LINERR)), (0, 0));
        bus.run(2);
        assert_eq!(bus.mcu.nets().level(bus.txd), Level::Floating, "{lincr:#x}");
        // It starts afresh.
        bus.set(LINCR, ON);
        let start = bus.now();
        bus.set(LINCR, TX_HEADER);
        let end = bus.until(LIDOK);
        assert_eq!((end - start) / BIT, 34);
    }
}

/// Section 15.5.4: listening mode in LIN mode, where a command sees its own
/// bits without a bus.
#[test]
fn a_header_in_listening_mode_stays_inside() {
    let mut bus = Bus::with(ON | LISTENING);
    bus.is_wired = false;
    let start = bus.now();
    bus.set(LINCR, TX_HEADER | LISTENING);
    bus.until(LIDOK | LERR);
    assert_eq!(bus.get(LINERR), 0);
    assert_eq!(bus.sent(start, 34), [true; 34]);
}

/// What the controller reads on a pin that nothing holds is noise.
#[test]
fn a_floating_rxd_in_a_byte_is_a_finding() {
    let mut bus = Bus::with(RECEIVER);
    let rxd = bus.rxd;
    bus.mcu.drive(rxd, Drive::HighZ);
    bus.mcu.sim.allow(FindingKind::FloatingInput);
    for _ in 0..12 * BIT {
        bus.mcu.step().unwrap();
    }
    let kinds: Vec<_> = bus.mcu.sim.findings().iter().map(|finding| finding.kind).collect();
    assert_eq!(kinds, [FindingKind::FloatingInput]);
}
