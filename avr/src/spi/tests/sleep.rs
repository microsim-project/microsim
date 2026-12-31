//! The SPI as a slave in the sleep modes that stop clkI/O.
//!
//! Section 9.1.2: "The I/O clock is used by the majority of the I/O modules,
//! like Timer/Counters, SPI, and USART." Table 10-1 has every sleep mode but
//! idle stop it, and lists nothing of the SPI among what wakes the chip.

use super::super::{SPCR, SPDR, SPSR};
use super::*;
use crate::exint::{EICRA, EIMSK};
use crate::sleep::Mode;
use crate::system::SMCR;
use crate::testing::{build_for, crystal};

/// When the chip is woken. It sleeps from well before 100 us.
const WOKEN: Time = Time::from_us(500);
/// When it runs again at the latest: 16K CK of 16 MHz later (table 9-6).
const AWAKE: Time = Time::from_us(1600);

/// A slave in mode 0 that has 0x5A to send and goes to sleep in `mode`, with
/// the bench as its master, and INT0's low level to wake it at [`WOKEN`]. The
/// drivers and nets are those of [`master_of`]. If `selected`, SS is low from
/// 20 us.
fn sleeper(mode: Mode, selected: bool) -> (Standalone, [DriverId; 3], NetId) {
    const HANDLER: u16 = 64;
    let mut mcu = build_for(crystal(16_000_000), |a| {
        a.jmp(HANDLER + 8);
        while a.here() < HANDLER {
            a.jmp(HANDLER);
        }
        // INT0 is off after the first.
        a.ldi(16, 0).sts(EIMSK, 16).reti();
        while a.here() < HANDLER + 8 {
            a.nop();
        }
        a.ldi(16, MISO).out(0x04, 16);
        a.ldi(16, SPE).sts(SPCR, 16).ldi(16, 0x5A).sts(SPDR, 16);
        a.ldi(16, 0).sts(EICRA, 16).ldi(16, 1).sts(EIMSK, 16);
        // About 48 us, in which a byte can begin.
        a.ldi(17, 0);
        let wait = a.here();
        a.subi(17, 1).brne(wait);
        a.ldi(16, (mode.code() as u8) << 1 | 1).sts(SMCR, 16).sei().sleep();
        let done = a.here();
        a.rjmp(done);
    });
    mcu.sim.allow(FindingKind::ClockStopped);
    let (drivers, [_, miso]) = master_of(&mut mcu, SPE);
    let int0 = bench(&mut mcu, "PD2", Drive::High);
    mcu.driver_schedule(int0, Drive::Low, WOKEN);
    if selected {
        mcu.driver_schedule(drivers[0], Drive::Low, Time::from_us(20));
    }
    (mcu, drivers, miso)
}

/// Run to `time`.
fn to(mcu: &mut Standalone, time: Time) {
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// SPIF, and then SPDR if it is set.
fn received(mcu: &mut Standalone) -> Option<u32> {
    let spif = mcu.read(SPSR.into(), Size::Byte).unwrap() & u32::from(SPIF) != 0;
    spif.then(|| mcu.read(SPDR.into(), Size::Byte).unwrap())
}

fn lost(mcu: &Standalone) -> Vec<Time> {
    mcu.sim.findings().iter().map(|finding| finding.time).collect()
}

const HALF: Time = Time::from_us(2);

/// What a master sends to another slave, with SS high, is no byte of this one.
/// It takes one sent to it after the wake.
#[test]
fn a_deselected_slave_sleeps_through_the_bytes_of_others() {
    for mode in Mode::ATMEGA328P {
        let (mut mcu, [ss, sck, mosi], _) = sleeper(mode, false);
        clock_in(&mut mcu, [sck, mosi], Time::from_us(100), HALF, SPE, 0xC3);
        to(&mut mcu, AWAKE);
        assert_eq!(received(&mut mcu), None, "{mode:?}");
        mcu.drive(ss, Drive::Low);
        let end = clock_in(&mut mcu, [sck, mosi], AWAKE + HALF, HALF, SPE, 0x96);
        to(&mut mcu, end + HALF);
        assert_eq!(received(&mut mcu), Some(0x96), "{mode:?}");
        assert_eq!(lost(&mcu), [], "{mode:?}");
    }
}

/// A byte that a master sends while the chip sleeps is lost, which is a finding
/// at the second edge that the control logic did not sample. It neither wakes
/// the chip nor sets SPIF. The next byte is as if it had not been.
#[test]
fn a_byte_sent_to_a_sleeping_slave_is_lost_and_a_finding() {
    for mode in Mode::ATMEGA328P {
        for selected in [true, false] {
            let (mut mcu, [ss, sck, mosi], miso) = sleeper(mode, selected);
            let start = Time::from_us(100);
            mcu.driver_schedule(ss, Drive::Low, start);
            let end = clock_in(&mut mcu, [sck, mosi], start, HALF, SPE, 0xC3);
            mcu.driver_schedule(ss, Drive::High, end + HALF);
            to(&mut mcu, end);
            assert!(mcu.cpu.sleeping, "{mode:?}");
            // 0x5A's first bit, or what a deselected slave has.
            let held = if selected { Level::Low } else { Level::Unknown };
            assert_eq!(mcu.nets().level(miso), held, "{mode:?}");
            to(&mut mcu, AWAKE);
            assert_eq!(received(&mut mcu), None, "{mode:?}");
            assert_eq!(lost(&mcu), [start + HALF + HALF], "{mode:?}");
            mcu.drive(ss, Drive::Low);
            let end = clock_in(&mut mcu, [sck, mosi], AWAKE + HALF, HALF, SPE, 0x96);
            to(&mut mcu, end + HALF);
            assert_eq!(received(&mut mcu), Some(0x96), "{mode:?}");
            assert_eq!(lost(&mcu).len(), 1, "{mode:?}");
        }
    }
}

/// A slave that wakes in the middle of a byte has missed its first bits, and so
/// takes the bits of the next one with it: here 3 bits come in sleep, and SPIF
/// rises with the 3rd bit of the next byte.
#[test]
fn a_slave_that_wakes_during_a_byte_is_out_of_step_with_the_master() {
    let (mut mcu, [_, sck, mosi], _) = sleeper(Mode::PowerDown, true);
    let clock = |mcu: &mut Standalone, bits: &[u8], start: Time| {
        for (index, bit) in (0..).zip(bits) {
            let at = |n: u64| start + Time::from_ps(HALF.as_ps() * (2 * index + n));
            mcu.driver_schedule(mosi, if *bit == 1 { Drive::High } else { Drive::Low }, at(0));
            mcu.driver_schedule(sck, Drive::High, at(1));
            mcu.driver_schedule(sck, Drive::Low, at(2));
        }
        start + Time::from_us(4 * bits.len() as u64 + 1)
    };
    clock(&mut mcu, &[1, 1, 1], Time::from_us(100));
    let end = clock(&mut mcu, &[0, 1, 0, 1, 1, 0, 0], AWAKE);
    to(&mut mcu, end);
    assert_eq!(received(&mut mcu), None);
    let end = clock(&mut mcu, &[1], end);
    to(&mut mcu, end);
    assert_eq!(received(&mut mcu), Some(0b0101_1001));
    assert_eq!(lost(&mcu).len(), 1);
}

/// A byte under way as the chip goes to sleep goes on after the wake, if the
/// master waits. An edge that SCK has not yet gone back from is sampled then.
#[test]
fn a_byte_whose_clock_pauses_for_the_sleep_goes_on_after_it() {
    for (mode, edge_in_sleep) in Mode::ATMEGA328P.into_iter().flat_map(|m| [(m, false), (m, true)])
    {
        let (mut mcu, [_, sck, mosi], miso) = sleeper(mode, true);
        let byte = 0xC3u8;
        // Three bits before the sleep, and the rest after it.
        for index in 0..8 {
            let first = if index < 3 { Time::from_us(22) } else { AWAKE };
            let at = |n: u64| first + Time::from_us(2 * index + n);
            let bit = byte >> (7 - index) & 1 != 0;
            let rise = if index == 3 && edge_in_sleep { Time::from_us(200) } else { at(1) };
            let setup = if rise < at(0) { rise - HALF } else { at(0) };
            mcu.driver_schedule(mosi, if bit { Drive::High } else { Drive::Low }, setup);
            mcu.driver_schedule(sck, Drive::High, rise);
            mcu.driver_schedule(sck, Drive::Low, at(2));
        }
        to(&mut mcu, Time::from_us(150));
        assert!(mcu.cpu.sleeping, "{mode:?}");
        assert_eq!(mcu.nets().level(miso), Level::High, "0x5A's fourth bit");
        to(&mut mcu, AWAKE + Time::from_us(30));
        assert_eq!(received(&mut mcu), Some(byte.into()), "{mode:?}, {edge_in_sleep}");
        assert_eq!(lost(&mcu), [], "{mode:?}, {edge_in_sleep}");
    }
}
