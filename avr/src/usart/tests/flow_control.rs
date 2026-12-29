//! RTS and CTS on USART1 of the ATmega16U2, Atmel-7799E sections 18.10 and
//! 18.11.5, and of the ATmega32U4, Atmel-7766J sections 18.9 and 18.11.5.

use super::*;
use crate::testing::{Board, build_for, in_u1};
use crate::usart::{CTSEN, RTSEN, RXEN, TXEN};
use crate::{atmega16u2, atmega32u4};

const UCSR1A: u32 = 0xC8;
const UCSR1B: u32 = 0xC9;
const UCSR1D: u32 = 0xCB;
const UBRR1L: u32 = 0xCC;
const UDR1: u32 = 0xCE;

/// DDRB, DDRD and PORTD, on both chips.
const DDRB: u32 = 0x24;
const DDRD: u32 = 0x2A;
const PORTD: u32 = 0x2B;

const FRAME: u64 = 10 * BIT_CYCLES;

/// A chip whose program does nothing, with the bench on its USART's pins.
struct Bench {
    mcu: Standalone,
    name: &'static str,
    rts: NetId,
    txd: NetId,
    /// Drives CTS, low at first.
    cts: DriverId,
    /// Drives RXD, high at first.
    rxd: DriverId,
}

impl Bench {
    /// The USART on at 500 kBd with `flow` in UCSR1D. On the ATmega32U4, where
    /// "Data Direction Register bit must be correctly set to enable the pin
    /// as an output" (section 18.11.5), RTS is an output.
    fn new(name: &'static str, flow: u8) -> Bench {
        let (device, rts, cts) = match name {
            "ATmega16U2-AU" => (atmega16u2::device(), "PD6", "PD7"),
            _ => (atmega32u4::device(), "PB7", "PD5"),
        };
        let mut board = Board::new(device).crystal(16_000_000).unprogram("CKDIV8");
        if name == "ATmega32U4-AU" {
            board = board.fuse("CKSEL", 0b1111).fuse("SUT", 0b01).unprogram("JTAGEN");
        }
        let board = board.unprogram("HWBE").skip_start_up();
        let mut mcu = build_for(board, |a| {
            a.halt();
        });
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let [rts, cts, txd, rxd] = [rts, cts, "PD3", "PD2"].map(|pin| mcu.pad(pin).unwrap());
        let [cts, rxd] =
            [cts, rxd].map(|net| mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER));
        mcu.drive(cts, Drive::Low);
        mcu.drive(rxd, Drive::High);
        let mut bench = Bench { mcu, name, rts, txd, cts, rxd };
        bench.run_to(10);
        if name == "ATmega32U4-AU" {
            bench.write(DDRB, 1 << 7);
        }
        bench.write(UBRR1L, 1);
        bench.write(UCSR1D, flow);
        bench.write(UCSR1B, TXEN | RXEN);
        bench
    }

    fn write(&mut self, addr: u32, value: u8) {
        self.mcu.write(addr, Size::Byte, value.into()).unwrap();
    }

    fn read(&mut self, addr: u32) -> u8 {
        self.mcu.read(addr, Size::Byte).unwrap() as u8
    }

    /// Run to the cycle `n`.
    fn run_to(&mut self, n: u64) {
        while !matches!(self.mcu.advance_to(cycle(n)), Ok(Stop::Deadline)) {
            assert!(self.mcu.sim.now() <= cycle(n));
        }
    }

    fn level(&self, net: NetId) -> Level {
        self.mcu.nets().level(net)
    }

    /// The start bits and bytes sent on TXD, in cycles.
    fn sent(&self) -> Vec<(u64, u8)> {
        let frames = decode(&self.mcu, self.txd, BIT);
        frames.into_iter().map(|(time, byte)| (time.as_ps() / CYCLE_PS, byte)).collect()
    }

    /// Send `byte` to RXD with its start bit at the cycle `n`.
    fn receive(&mut self, n: u64, byte: u8) {
        send(&mut self.mcu, self.rxd, cycle(n), BIT, byte, true);
    }
}

const CHIPS: [&str; 2] = ["ATmega16U2-AU", "ATmega32U4-AU"];

/// "RTS will rise at 2/3 of the last received stop bit if the receive fifo is
/// full" (sections 18.10.1 and 18.9.1), and not for the first byte. Figure
/// 18-8: it falls with the read that takes the FIFO from 2 to 1.
#[test]
fn rts_is_high_while_the_receive_fifo_is_full() {
    for name in CHIPS {
        let mut bench = Bench::new(name, RTSEN);
        for (i, byte) in [0x11, 0x22].into_iter().enumerate() {
            bench.receive(1000 + FRAME * i as u64, byte);
        }
        let stop_bit = 1000 + FRAME + 9 * BIT_CYCLES;
        bench.run_to(stop_bit + BIT_CYCLES / 2);
        assert_eq!(bench.level(bench.rts), Level::Low, "{name}");
        bench.run_to(stop_bit + BIT_CYCLES * 3 / 4);
        assert_eq!(bench.level(bench.rts), Level::High, "{name}");
        bench.run_to(3000);
        assert_eq!(bench.level(bench.rts), Level::High, "{name}");
        assert_eq!(bench.read(UDR1), 0x11);
        bench.run_to(3010);
        assert_eq!(bench.level(bench.rts), Level::Low, "{name}");
        assert_eq!(bench.read(UDR1), 0x22);
    }
}

/// "Even after a RTS rise, an extra-data can still be received and stored in
/// the Receive Shift Register." Figure 18-9: the first read then leaves RTS
/// high, and the second has it fall.
#[test]
fn a_byte_sent_after_rts_has_risen_is_kept() {
    for name in CHIPS {
        let mut bench = Bench::new(name, RTSEN);
        for (i, byte) in [0x11, 0x22, 0x33].into_iter().enumerate() {
            bench.receive(1000 + FRAME * i as u64, byte);
        }
        bench.run_to(3000);
        for (n, byte, rts) in
            [(3010, 0x11, Level::High), (3020, 0x22, Level::Low), (3030, 0x33, Level::Low)]
        {
            assert_eq!(bench.read(UDR1), byte);
            bench.run_to(n);
            assert_eq!(bench.level(bench.rts), rts, "{name} after {byte:#x}");
        }
        assert_eq!(bench.read(UCSR1A), UDRE);
    }
}

/// Disabling the receiver flushes the FIFO, so RTS falls: Atmel-7799E section
/// 18.7.6.
#[test]
fn disabling_the_receiver_has_rts_fall() {
    let mut bench = Bench::new("ATmega16U2-AU", RTSEN);
    bench.receive(1000, 0x11);
    bench.receive(1000 + FRAME, 0x22);
    bench.run_to(3000);
    assert_eq!(bench.level(bench.rts), Level::High);
    bench.write(UCSR1B, TXEN);
    bench.run_to(3010);
    assert_eq!(bench.level(bench.rts), Level::Low);
}

/// Atmel-7799E table 12-10: RTSEN makes RTS an output whatever DDRD6 says, and
/// clearing it gives the pin back.
#[test]
fn rts_is_an_output_on_the_atmega16u2_while_rtsen_is_set() {
    let mut bench = Bench::new("ATmega16U2-AU", 0);
    bench.run_to(20);
    assert_eq!(bench.level(bench.rts), Level::Floating);
    bench.write(UCSR1D, RTSEN);
    bench.run_to(30);
    assert_eq!(bench.level(bench.rts), Level::Low);
    bench.write(UCSR1D, 0);
    bench.run_to(40);
    assert_eq!(bench.level(bench.rts), Level::Floating);
}

/// Atmel-7766J section 18.11.5: "Data Direction Register bit must be correctly
/// set to enable the pin as an output."
#[test]
fn rts_on_the_atmega32u4_needs_its_direction_bit() {
    let mut bench = Bench::new("ATmega32U4-AU", RTSEN);
    bench.run_to(20);
    assert_eq!(bench.level(bench.rts), Level::Low);
    bench.write(DDRB, 0);
    bench.run_to(30);
    assert_eq!(bench.level(bench.rts), Level::Floating);
}

/// "Transmission is allowed if CTS = 0", and the pin "is sampled at each CPU
/// write". What it does between there and the start bit does not matter.
#[test]
fn a_byte_written_while_cts_is_low_is_sent() {
    for name in CHIPS {
        let mut bench = Bench::new(name, CTSEN);
        bench.run_to(1000);
        bench.write(UDR1, 0x55);
        bench.mcu.driver_schedule(bench.cts, Drive::High, cycle(1001));
        bench.run_to(3000);
        let sent = bench.sent();
        assert_eq!(sent.len(), 1, "{name}");
        assert_eq!(sent[0].1, 0x55);
        assert!((1001..=1000 + BIT_CYCLES + 1).contains(&sent[0].0), "{sent:?}");
        assert_eq!(bench.read(UCSR1A), TXC | UDRE);
    }
}

/// CTS high holds a byte back until it falls, as byte 2 in figure 18-10. TXC1
/// is not set while it waits.
#[test]
fn a_byte_written_while_cts_is_high_waits_until_it_falls() {
    for name in CHIPS {
        let mut bench = Bench::new(name, CTSEN);
        bench.mcu.drive(bench.cts, Drive::High);
        bench.run_to(1000);
        bench.write(UDR1, 0x55);
        bench.run_to(5000);
        assert_eq!(bench.sent(), [], "{name}");
        assert_eq!(bench.read(UCSR1A), 0);
        bench.mcu.driver_schedule(bench.cts, Drive::Low, cycle(5001));
        bench.run_to(7000);
        let sent = bench.sent();
        assert_eq!(sent.len(), 1, "{name}");
        assert!((5001..=5001 + BIT_CYCLES + 1).contains(&sent[0].0), "{sent:?}");
        assert_eq!(bench.read(UCSR1A), TXC | UDRE);
    }
}

/// CTS "is sampled [...] at the middle of the last stop bit that is currently
/// being sent": high there, it holds back the next byte, though it was low as
/// the CPU wrote that. High before and low there, it does not.
#[test]
fn cts_is_sampled_in_the_middle_of_the_stop_bit() {
    for name in CHIPS {
        for (rises, falls, held) in [(8, 1000, true), (1, 8, false)] {
            let mut bench = Bench::new(name, CTSEN);
            bench.run_to(1000);
            bench.write(UDR1, 0x11);
            bench.run_to(1040);
            bench.write(UDR1, 0x22);
            bench.run_to(1050);
            let start = 1000 + BIT_CYCLES;
            let cts = bench.cts;
            let at = |bits| cycle(start + bits * BIT_CYCLES);
            bench.mcu.driver_schedule(cts, Drive::High, at(rises));
            bench.mcu.driver_schedule(cts, Drive::Low, at(falls));
            bench.run_to(start + 30 * BIT_CYCLES);
            assert_eq!(bench.sent().len(), if held { 1 } else { 2 }, "{name}");
            assert_eq!(bench.read(UCSR1A) & TXC != 0, !held, "{name}");
        }
    }
}

/// Clearing CTSEN lets a byte go that CTS held back: "Transmission is always
/// allowed."
#[test]
fn without_ctsen_cts_does_not_matter() {
    let mut bench = Bench::new("ATmega16U2-AU", CTSEN);
    bench.mcu.drive(bench.cts, Drive::High);
    bench.run_to(1000);
    bench.write(UDR1, 0x55);
    bench.run_to(2000);
    assert_eq!(bench.sent(), []);
    bench.write(UCSR1D, 0);
    bench.run_to(3000);
    bench.write(UDR1, 0x66);
    bench.run_to(4000);
    let bytes: Vec<u8> = bench.sent().into_iter().map(|(_, byte)| byte).collect();
    assert_eq!(bytes, [0x55, 0x66]);
}

/// Atmel-7799E table 12-10: CTSEN makes CTS an input whatever DDRD7 says, with
/// its pull-up as PORTD7 says.
#[test]
fn cts_is_an_input_on_the_atmega16u2_while_ctsen_is_set() {
    let mut bench = Bench::new("ATmega16U2-AU", 0);
    bench.mcu.drive(bench.cts, Drive::HighZ);
    let pin = bench.mcu.pad("PD7").unwrap();
    bench.write(DDRD, 1 << 7);
    bench.run_to(20);
    assert_eq!(bench.level(pin), Level::Low);
    bench.write(PORTD, 1 << 7);
    bench.write(UCSR1D, CTSEN);
    bench.run_to(30);
    assert_eq!(bench.level(pin), Level::High);
    // Only the pull-up is left, which the bench overcomes.
    bench.mcu.drive(bench.cts, Drive::Low);
    bench.run_to(40);
    assert_eq!(bench.level(pin), Level::Low);
}

/// A floating CTS works by luck on hardware.
#[test]
fn a_floating_cts_is_a_finding() {
    let mut bench = Bench::new("ATmega32U4-AU", CTSEN);
    bench.mcu.sim.allow(FindingKind::FloatingInput);
    bench.mcu.drive(bench.cts, Drive::HighZ);
    bench.run_to(1000);
    bench.write(UDR1, 0x55);
    bench.run_to(1010);
    let findings = bench.mcu.sim.findings();
    assert!(findings.iter().any(|finding| finding.by == "a USART's CTS"), "{findings:?}");
}

/// Atmel-7766J section 18.11.5: bits 7 to 2 "are reserved and will be read as
/// '0'. Do not set these bits."
#[test]
fn setting_a_reserved_bit_of_ucsr1d_faults() {
    for name in CHIPS {
        let mut bench = Bench::new(name, CTSEN | RTSEN);
        assert_eq!(bench.read(UCSR1D), CTSEN | RTSEN);
        for bit in 2..8 {
            let what = "setting a reserved bit of the USART's UCSRnD";
            let fault = in_peripheral("USART1", PeripheralFault::Undefined { what });
            let written = bench.mcu.write(UCSR1D, Size::Byte, 1 << bit);
            assert_eq!(written, Err(in_u1(bench.name, fault)), "bit {bit}");
        }
    }
}
