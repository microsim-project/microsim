//! Start frame detection on USART0 of the ATtiny841 at 8 MHz, whose RXD0 is
//! PA2. The sections and tables cited are doc8495H's.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{Fault, PeripheralFault};

use super::super::{MASTER_SPI, RXC, RXCIE, RXEN, RXS, RXSIE, SFDE, SYNCHRONOUS, TXEN, U2X};
use crate::asm::Asm;
use crate::attiny841::{PART, Standalone, device};
use crate::testing::{Board, build_for, in_peripheral, in_u1};

// The registers' addresses, chapter 27.
const MCUCR: u16 = 0x55;
const DIDR0: u16 = 0x60;
const CCP: u16 = 0x71;
const CLKCR: u16 = 0x72;
const UDR0: u16 = 0x80;
const UBRR0L: u16 = 0x81;
const UCSR0D: u16 = 0x83;
const UCSR0C: u16 = 0x84;
const UCSR0B: u16 = 0x85;
const UCSR0A: u16 = 0x86;

/// UBRR0 of 9600 bits per second in table 18-8, and a bit of it.
const UBRR: u8 = 51;
const BIT: Time = Time::from_us(104);

/// Where the handlers begin. That of RXS clears it and counts in r20, and that
/// of RXC reads the byte to r19 and counts in r21.
const HANDLERS: u16 = 0x20;

/// SE of MCUCR, and SM1:0 of each mode in table 7-2.
const SE: u8 = 1 << 5;
const MODES: [u8; 3] = [0, 0b01 << 3, 0b10 << 3];
const STANDBY: u8 = 0b11 << 3;

/// A chip on `board` with `d` in UCSR0D and `b` in UCSR0B that then runs `main`
/// and idles, with interrupts enabled, and a driver on RXD0, which is high.
fn chip(board: Board, [d, b]: [u8; 2], main: impl FnOnce(&mut Asm)) -> (Standalone, DriverId) {
    let mut mcu = build_for(board, |a| {
        a.rjmp(HANDLERS + 0x10);
        // Table 9-1: USART0_RXS is vector 22, and USART0_RXC 23.
        while a.here() < HANDLERS {
            match a.here() {
                21 => a.rjmp(HANDLERS),
                22 => a.rjmp(HANDLERS + 8),
                _ => a.nop(),
            };
        }
        a.ldi(17, RXSIE | RXS | SFDE).sts(UCSR0D, 17).subi(20, 0xFF).reti();
        while a.here() < HANDLERS + 8 {
            a.nop();
        }
        a.lds(19, UDR0).subi(21, 0xFF).reti();
        while a.here() < HANDLERS + 0x10 {
            a.nop();
        }
        for (addr, value) in [(UBRR0L, UBRR), (UCSR0D, d), (UCSR0B, b)] {
            a.ldi(16, value).sts(addr, 16);
        }
        a.sei();
        main(a);
        let idle = a.here();
        a.nop().rjmp(idle);
    });
    let rxd = mcu.pad("PA2").unwrap();
    let mut bench = mcu.sim.component_build("J1", None).on(mcu.rails);
    let rxd = bench.driver_add(rxd, Electrical::PLACEHOLDER);
    mcu.drive(rxd, Drive::High);
    (mcu, rxd)
}

/// An ATtiny841 at 8 MHz from its calibrated oscillator, with which standby
/// mode is a fault.
fn board() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up()
}

fn sleeps(mode: u8) -> impl Fn(&mut Asm) {
    move |a| {
        a.ldi(16, SE | mode).sts(MCUCR, 16).sleep();
    }
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(addr.into(), Size::Byte).unwrap() as u8
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(addr.into(), Size::Byte, value.into()).unwrap();
}

/// Send `byte` in 8N1 with bits of `bit` from `start` on.
fn send(mcu: &mut Standalone, rxd: DriverId, byte: u8, start: Time, bit: Time) {
    let frame = u16::from(byte) << 1 | 1 << 9;
    for n in 0..10 {
        let drive = if frame >> n & 1 != 0 { Drive::High } else { Drive::Low };
        mcu.driver_schedule(rxd, drive, start + bit * n);
    }
}

const START: Time = Time::from_ms(1);

fn undefined(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("USART0", PeripheralFault::Undefined { what }))
}

fn unmodelled(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("USART0", PeripheralFault::Unmodelled { what }))
}

/// Section 18.12.5: RXS "is set when a start condition is detected on the RxDn
/// line", "a high (IDLE) to low (START) transition", and "can only be cleared
/// by writing a logical one". The edges within the frame are no start
/// condition.
#[test]
fn a_start_condition_sets_rxs() {
    // RXSIE without the interrupt, as I is clear.
    let (mut mcu, rxd) = chip(board(), [RXSIE | SFDE, RXEN], |a| _ = a.cli());
    send(&mut mcu, rxd, 0x55, START, BIT);
    send(&mut mcu, rxd, 0x55, START + BIT * 10, BIT);
    mcu.advance_to(START - Time::from_us(1)).unwrap();
    assert_eq!(get(&mut mcu, UCSR0D), RXSIE | SFDE);
    mcu.advance_to(START + Time::from_us(1)).unwrap();
    assert_eq!(get(&mut mcu, UCSR0D), RXSIE | RXS | SFDE);
    set(&mut mcu, UCSR0D, RXSIE | SFDE);
    assert_eq!(get(&mut mcu, UCSR0D), RXSIE | RXS | SFDE);
    set(&mut mcu, UCSR0D, RXSIE | RXS | SFDE);
    mcu.advance_to(START + BIT * 10 - Time::from_us(1)).unwrap();
    assert_eq!(get(&mut mcu, UCSR0D), RXSIE | SFDE);
    mcu.advance_to(START + BIT * 10 + Time::from_us(1)).unwrap();
    assert_eq!(get(&mut mcu, UCSR0D), RXSIE | RXS | SFDE);
}

/// Section 18.9.4: it "works both in asynchronous and synchronous modes". Here
/// the chip is a slave on XCK0, PA3. The edges within the frame are no start
/// condition either.
#[test]
fn a_start_condition_sets_rxs_in_synchronous_mode() {
    let (mut mcu, rxd) = chip(board(), [RXSIE | SFDE, 0], |a| {
        a.cli().ldi(16, SYNCHRONOUS | 0b11 << 1).sts(UCSR0C, 16);
        a.ldi(16, RXEN).sts(UCSR0B, 16);
    });
    let xck = mcu.pad("PA3").unwrap();
    let mut bench = mcu.sim.component_build("J2", None).on(mcu.rails);
    let xck = bench.driver_add(xck, Electrical::PLACEHOLDER);
    mcu.drive(xck, Drive::Low);
    // RXD changes at the rising edge of XCK, and is sampled at the falling one
    // (table 18-14).
    for n in 0..10 {
        mcu.driver_schedule(xck, Drive::High, START + BIT * n);
        mcu.driver_schedule(xck, Drive::Low, START + BIT * n + Time::from_us(52));
    }
    send(&mut mcu, rxd, 0x55, START, BIT);
    mcu.advance_to(START + Time::from_us(60)).unwrap();
    assert_eq!(get(&mut mcu, UCSR0D), RXSIE | RXS | SFDE);
    set(&mut mcu, UCSR0D, RXSIE | RXS | SFDE);
    mcu.advance_to(START + BIT * 11).unwrap();
    assert_eq!(get(&mut mcu, UCSR0D), RXSIE | SFDE);
    assert_eq!(get(&mut mcu, UDR0), 0x55);
}

/// Section 18.12.5: bits 4 to 0 "are reserved and will always read zero". Table
/// 18-15: without SFDE the "Start frame detector" is "disabled".
#[test]
fn without_sfde_nothing_sets_rxs() {
    let (mut mcu, rxd) = chip(board(), [!SFDE, RXEN], |_| {});
    send(&mut mcu, rxd, 0x55, START, BIT);
    mcu.advance_to(START + BIT * 11).unwrap();
    assert_eq!(get(&mut mcu, UCSR0D), RXSIE);
    assert_eq!((mcu.cpu.r[20], get(&mut mcu, UDR0)), (0, 0x55));
}

/// Section 18.9.4: "the USART Receive Start Interrupt is generated immediately
/// when start is detected", and wakes the chip from every sleep mode. "After
/// start-up the rest of the data frame can be received". Table 18-15: with
/// RXCIE set too, both flags wake the chip.
#[test]
fn a_frame_wakes_the_chip_as_it_starts() {
    for mode in MODES {
        // It sleeps again after the first interrupt.
        let (mut mcu, rxd) = chip(board(), [RXSIE | SFDE, RXEN | RXCIE], sleeps(mode));
        send(&mut mcu, rxd, 0xA6, START, BIT);
        mcu.advance_to(START).unwrap();
        assert!(mcu.cpu.sleeping, "{mode:#b}");
        // Six cycles of start-up time, and the interrupt's response.
        mcu.advance_to(START + Time::from_us(5)).unwrap();
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (1, 0), "{mode:#b}");
        assert!(!mcu.cpu.sleeping, "{mode:#b}");
        mcu.advance_to(START + BIT * 10).unwrap();
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[19]), (1, 1, 0xA6), "{mode:#b}");
    }
}

/// Section 18.9.4: "When using the feature without start interrupt, the start
/// detection logic activates the internal 8 MHz oscillator and the USART clock
/// while the frame is being received, only. Other clocks remain stopped until
/// the Receive Complete Interrupt wakes up the MCU."
#[test]
fn a_frame_wakes_the_chip_once_it_is_received() {
    for mode in MODES {
        let (mut mcu, rxd) = chip(board(), [SFDE, RXEN | RXCIE], sleeps(mode));
        // Less than half a bit is noise, which wakes nothing.
        mcu.driver_schedule(rxd, Drive::Low, START - BIT * 2);
        mcu.driver_schedule(rxd, Drive::High, START - BIT * 2 + Time::from_us(30));
        send(&mut mcu, rxd, 0xA6, START, BIT);
        // The stop bit is sampled up to its tenth of 16 samples.
        mcu.advance_to(START + BIT * 9 + Time::from_us(50)).unwrap();
        assert!(mcu.cpu.sleeping, "{mode:#b}");
        mcu.advance_to(START + BIT * 10).unwrap();
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[19]), (0, 1, 0xA6), "{mode:#b}");
    }
}

/// Section 7.1.2: the modes other than idle halt clkI/O, which clocks the USART
/// without the detector.
#[test]
fn without_sfde_a_sleeping_chip_receives_nothing() {
    for mode in MODES {
        let (mut mcu, rxd) = chip(board(), [RXSIE, RXEN | RXCIE], sleeps(mode));
        send(&mut mcu, rxd, 0xA6, START, BIT);
        mcu.advance_to(START + BIT * 20).unwrap();
        let received = u8::from(mode == MODES[0]);
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, received), "{mode:#b}");
    }
}

/// Table 10-4: DIEOE and DIEOV of PA2 have RXEN0 and SFDE0, which keep on the
/// input that ADC2D disables.
#[test]
fn the_detector_keeps_the_input_on_that_didr0_disables() {
    for (d, byte) in [(RXSIE | SFDE, Some(0x55)), (RXSIE, None)] {
        let (mut mcu, rxd) = chip(board(), [d, RXEN], |a| {
            a.cli().ldi(16, 1 << 2).sts(DIDR0, 16);
        });
        send(&mut mcu, rxd, 0x55, START, BIT);
        mcu.advance_to(START + BIT * 11).unwrap();
        let received = get(&mut mcu, UCSR0A) & RXC != 0;
        // A disabled input reads low, which is a break.
        let read = get(&mut mcu, UDR0);
        assert_eq!((received && read == 0x55).then_some(read), byte);
    }
}

/// Table 18-15: SFDE with neither RXSIE nor RXCIE is "Reserved".
#[test]
fn the_detector_with_no_interrupt_is_undefined() {
    let (mut mcu, rxd) = chip(board(), [SFDE, RXEN], |_| {});
    send(&mut mcu, rxd, 0x55, START, BIT);
    let what =
        "the USART's start frame detection with neither RXSIEn nor RXCIEn set (UCSRnD SFDEn)";
    assert_eq!(mcu.advance_to(START + BIT).map(drop), Err(undefined(what)));
}

/// Tables 18-4 and 18-5 end at 115.2 kbps. UBRR0 of 8 with U2X0 is within 3.5%
/// of it, and one of 4 is at 200 kbps.
#[test]
fn a_frame_faster_than_the_tables_is_undefined_in_sleep() {
    for (ubrr, fits) in [(8, true), (4, false)] {
        for (mode, fits) in [(MODES[0], true), (MODES[2], fits)] {
            let (mut mcu, rxd) = chip(board(), [RXSIE | SFDE, RXEN], |a| {
                a.ldi(16, ubrr).sts(UBRR0L, 16).ldi(16, U2X).sts(UCSR0A, 16);
                sleeps(mode)(a);
            });
            send(&mut mcu, rxd, 0x55, START, Time::from_us(u64::from(ubrr) + 1));
            let what = "a frame of more than 115.2 kbps in a sleep mode with the USART's start \
                        frame detection (UCSRnD SFDEn)";
            let ended = mcu.advance_to(START + BIT * 2).map(drop);
            assert_eq!(ended, if fits { Ok(()) } else { Err(undefined(what)) });
        }
    }
}

/// Section 18.9.4 has "the internal 8 MHz oscillator" clock the USART, and does
/// not say what does once a chip with another clock source is awake.
#[test]
fn the_detector_in_sleep_with_another_clock_source_is_undefined() {
    let crystal = board().crystal(8_000_000).fuse("CKSEL", 0b1101);
    for mode in [MODES[1], MODES[2], STANDBY] {
        let (mut mcu, rxd) = chip(crystal.clone(), [RXSIE | SFDE, RXEN], sleeps(mode));
        send(&mut mcu, rxd, 0x55, START, BIT);
        let what = "a USART's start frame detection in a sleep mode with another clock source \
                    than the calibrated oscillator (UCSRnD SFDEn)";
        assert_eq!(mcu.advance_to(START + BIT).map(drop), Err(undefined(what)));
    }
    // It is another one too after a change with CLKCR.
    let (mut mcu, rxd) = chip(board(), [RXSIE | SFDE, RXEN], |a| {
        // The ultra low power oscillator, table 6-1.
        a.ldi(17, 0b0100).ldi(16, 0xD8).sts(CCP, 16).sts(CLKCR, 17);
        a.ldi(17, 1 << 6 | 0b0100).ldi(16, 0xD8).sts(CCP, 16).sts(CLKCR, 17);
        sleeps(MODES[2])(a);
    });
    let late = Time::from_ms(50);
    send(&mut mcu, rxd, 0x55, late, BIT);
    assert!(mcu.advance_to(late + BIT).is_err());
}

/// What a frame that is on its way does in sleep, the datasheet does not say.
/// The synchronous mode in sleep has no model.
#[test]
fn sleeping_with_the_detector_and_a_frame_or_in_synchronous_mode_is_unmodelled() {
    let busy = "a sleep mode that stops clkI/O with the USART at work and its start frame \
                detection on (UCSRnD SFDEn)";
    let synchronous = "a USART's start frame detection in synchronous mode in a sleep mode that \
                       stops clkI/O (UCSRnD SFDEn)";
    for (addr, value, what) in [(UDR0, 0x55, busy), (UCSR0C, SYNCHRONOUS | 0b11 << 1, synchronous)]
    {
        let (mut mcu, _) = chip(board(), [RXSIE | SFDE, 0], |a| {
            // The mode is set with the receiver off.
            if addr == UCSR0C {
                a.ldi(16, value).sts(addr, 16).ldi(16, 1 << 3).sts(0x3A, 16);
            }
            a.ldi(16, RXEN | TXEN).sts(UCSR0B, 16);
            if addr == UDR0 {
                a.ldi(16, value).sts(addr, 16);
            }
            sleeps(MODES[2])(a);
        });
        assert_eq!(mcu.advance_to(START).map(drop), Err(unmodelled(what)));
    }
}

/// Chapter 19 gives master SPI mode, which has no start bits, without a word on
/// SFDE.
#[test]
fn the_detector_in_master_spi_mode_is_undefined() {
    let what = "the USART's start frame detection in master SPI mode (UCSRnD SFDEn)";
    let spi = u32::from(MASTER_SPI);
    let (mut mcu, _) = chip(board(), [0, 0], |_| {});
    set(&mut mcu, UCSR0D, SFDE);
    assert_eq!(mcu.write(UCSR0C.into(), Size::Byte, spi), Err(undefined(what)));
    let (mut mcu, _) = chip(board(), [0, 0], |_| {});
    set(&mut mcu, UCSR0C, MASTER_SPI);
    assert_eq!(mcu.write(UCSR0D.into(), Size::Byte, SFDE.into()), Err(undefined(what)));
}
