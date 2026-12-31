//! The TWI as a master that is at work as the chip goes to sleep.
//!
//! Section 22.7.3: "In all sleep modes other than Idle mode, the clock system
//! to the TWI is turned off." Section 10.4 has power-down mode allow "operation
//! of asynchronous modules only", of which the TWI's is its address match.

use super::super::{TWBR, TWCR, TWDR, TWSR};
use super::*;
use crate::exint::{EICRA, EIMSK};
use crate::sleep::Mode;
use crate::system::SMCR;
use crate::testing::{build_for, crystal};

const WOKEN: Time = Time::from_us(1000);

/// The chip as master of the target at [`ADDRESS`], which goes to sleep in the
/// mode with `smcr` during the address, or during the STOP after a data byte.
/// INT0's low level wakes it at [`WOKEN`]. r20 and r21 have the status codes.
fn sleeper(smcr: u8, in_stop: bool) -> Standalone {
    const HANDLER: u16 = 64;
    let mut mcu = build_for(crystal(16_000_000), |a| {
        a.jmp(HANDLER + 8);
        while a.here() < HANDLER {
            a.jmp(HANDLER);
        }
        a.ldi(16, 0).sts(EIMSK, 16).reti();
        while a.here() < HANDLER + 8 {
            a.nop();
        }
        // The pull-ups of SCL and SDA, and 100 kHz.
        a.ldi(16, 0b11 << 4).out(0x08, 16).ldi(16, 72).sts(TWBR, 16);
        a.ldi(16, 0).sts(EICRA, 16).ldi(16, 1).sts(EIMSK, 16);
        a.ldi(16, smcr).sts(SMCR, 16);
        let mut act = |byte: Option<u8>, control: u8| {
            if let Some(byte) = byte {
                a.ldi(16, byte).sts(TWDR, 16);
            }
            a.ldi(16, TWINT | TWEN | control).sts(TWCR, 16);
            let sleeps = if in_stop { control == TWSTO } else { byte == Some(ADDRESS << 1) };
            if sleeps {
                a.sei().sleep();
            }
            // TWINT is bit 7, and TWSTO, which a STOP clears, bit 4.
            let wait = a.here();
            a.lds(17, TWCR).word(if control == TWSTO { 0xFD14 } else { 0xFF17 }).rjmp(wait);
        };
        act(None, TWSTA);
        act(Some(ADDRESS << 1), 0);
        act(Some(0x5A), 0);
        act(None, TWSTO);
        a.lds(20, TWSR).halt();
    });
    let int0 = mcu.pad("PD2").unwrap();
    let mut button = mcu.sim.component_build("SW1", None).on(mcu.rails);
    let int0 = button.driver_add(int0, Electrical::PLACEHOLDER);
    mcu.drive(int0, Drive::High);
    mcu.driver_schedule(int0, Drive::Low, WOKEN);
    mcu
}

/// A master holds SCL and SDA as they are while the chip sleeps, and goes on
/// with its transfer after the wake. The target takes it all. Firmware that
/// sleeps with a transfer under way, such as the STOP that it did not wait for,
/// gets a finding.
#[test]
fn a_master_at_work_holds_the_bus_through_a_sleep_and_is_a_finding() {
    for (mode, in_stop) in
        Mode::ATMEGA328P.into_iter().flat_map(|mode| [(mode, false), (mode, true)])
    {
        let mut mcu = sleeper((mode.code() as u8) << 1 | 1, in_stop);
        mcu.sim.allow(FindingKind::ClockStopped);
        let log = target(&mut mcu, &[]);
        let case = format!("{mode:?}, STOP: {in_stop}");
        assert_eq!(mcu.run(200_000), Ok(Stop::Halted), "{case}");
        assert!(!mcu.cpu.sleeping, "{case}");
        assert_eq!(*log.lock().unwrap(), [Event::Address(ADDRESS << 1), Event::Took(0x5A)]);

        let found: Vec<_> = mcu.sim.findings().iter().map(|f| (f.kind, f.by, f.time)).collect();
        let [(FindingKind::ClockStopped, "the TWI as a master at work", slept)] = found[..] else {
            panic!("{case}: {found:?}");
        };
        let pins = bus(&mcu);
        for net in [pins.scl, pins.sda] {
            let moves = mcu.nets().history(net).iter().map(|&(time, _)| time);
            let asleep = moves.filter(|&time| time > slept + cycle(2) && time < WOKEN).count();
            assert_eq!(asleep, 0, "{case}");
            assert!(mcu.nets().history(net).last().unwrap().0 > WOKEN, "{case}");
        }
    }
}

/// A master that has set TWINT is not at work: it holds SCL low until TWINT is
/// cleared (section 22.5.5), asleep or not.
#[test]
fn a_master_that_waits_for_the_firmware_sleeps_without_a_finding() {
    let mut mcu = crate::testing::build(|a| {
        a.ldi(16, 0b11 << 4).out(0x08, 16);
        a.ldi(16, TWINT | TWEN | TWSTA).sts(TWCR, 16);
        let wait = a.here();
        a.lds(17, TWCR).word(0xFF17).rjmp(wait); // sbrs r17, 7
        a.ldi(16, 0b0101).sts(SMCR, 16).sleep().halt();
    });
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert!(mcu.cpu.sleeping);
    assert_eq!(mcu.nets().level(bus(&mcu).scl), Level::Low);
}

/// A reset while the master's clock is stopped starts it again.
#[test]
fn a_reset_in_the_sleep_of_a_master_lets_the_twi_run_again() {
    let mut mcu = sleeper(0b0101, false);
    mcu.sim.allow(FindingKind::ClockStopped);
    // The reset turns the pull-ups off, and no target acknowledges the address.
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(mcu.advance_to(Time::from_us(500)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    let reset = mcu.pad("PC6").unwrap();
    let mut button = mcu.sim.component_build("SW2", None).on(mcu.rails);
    let reset = button.driver_add(reset, Electrical::PLACEHOLDER);
    mcu.driver_schedule(reset, Drive::Low, Time::from_us(510));
    mcu.driver_schedule(reset, Drive::HighZ, Time::from_us(520));
    assert_eq!(mcu.advance_to(Time::from_us(530)), Ok(Stop::Deadline));
    let changes = |mcu: &Standalone| mcu.nets().history(bus(mcu).scl).len();
    let before = changes(&mcu);
    assert_eq!(mcu.advance_to(Time::from_ms(90)), Ok(Stop::Deadline));
    assert!(changes(&mcu) > before + 4, "SCL runs again");
}
