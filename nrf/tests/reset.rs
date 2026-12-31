//! The reset pin, nRESET. 4413_417 v1.11 sections 4.5.1.62 and 5.3.6.2.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, chip, level, program, wait};

const RESETREAS: u32 = 0x4000_0400;
const PSELRESET: [u32; 2] = [0x1000_1200, 0x1000_1204];
/// P0.18, connected.
const P0_18: u32 = 0x7FFF_FFD2;

/// A chip that sleeps, with `pselreset` in its UICR and P0.18 driven as `pin`
/// says since power-on.
fn board(pselreset: [u32; 2], pin: Drive) -> (Standalone, DriverId) {
    let mut mcu = chip();
    for (address, value) in [(0, 0x2004_0000), (4, 9), (8, 0xE7FD_BF30)]
        .into_iter()
        .chain(PSELRESET.into_iter().zip(pselreset))
    {
        program(&mut mcu, address, value);
    }
    let driver = bench(&mut mcu, "P0.18");
    mcu.sim.drive(driver, pin);
    (mcu, driver)
}

/// Section 5.3.6.2: "A pin reset is generated when the physical reset pin on
/// the device is asserted." RESETPIN is bit 0 of RESETREAS.
#[test]
fn a_low_reset_pin_holds_the_chip_in_reset() {
    let (mut mcu, pin) = board([P0_18; 2], Drive::HighZ);
    wait(&mut mcu, Time::from_us(10));
    assert!(!mcu.chip.held_in_reset());
    // The pin has a pull-up.
    assert_eq!((level(&mcu, "P0.18"), mcu.get(RESETREAS)), (Level::High, 0));
    mcu.sim.drive(pin, Drive::Low);
    wait(&mut mcu, Time::from_us(10));
    assert!(mcu.chip.held_in_reset());
    wait(&mut mcu, Time::from_ms(1));
    assert!(mcu.chip.held_in_reset());
    mcu.sim.drive(pin, Drive::HighZ);
    wait(&mut mcu, Time::from_us(10));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcu.get(RESETREAS), 1);
}

#[test]
fn a_short_pulse_on_the_reset_pin_resets_the_chip() {
    let (mut mcu, pin) = board([P0_18; 2], Drive::HighZ);
    wait(&mut mcu, Time::from_us(10));
    let at = mcu.now() + Time::from_ns(1003);
    mcu.driver_schedule(pin, Drive::Low, at);
    mcu.driver_schedule(pin, Drive::HighZ, at + Time::from_ns(5));
    wait(&mut mcu, Time::from_us(5));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcu.get(RESETREAS), 1);
}

/// Section 5.3.8.3: with a reset pin the chip starts tPOR and tPINR after
/// power-on, when the pin has risen.
#[test]
fn a_reset_pin_low_from_power_on_extends_the_power_on_reset() {
    let (mut mcu, pin) = board([P0_18; 2], Drive::Low);
    wait(&mut mcu, Time::from_ms(1));
    assert!(mcu.chip.held_in_reset());
    mcu.sim.drive(pin, Drive::HighZ);
    wait(&mut mcu, Time::from_us(10));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcu.get(RESETREAS), 0);
}

/// Section 4.5.1.62: "If values are not the same, there will be no nRESET
/// function exposed on a GPIO. As a result, the device will always start
/// independently of the levels present on any of the GPIOs." 1 is Disconnect.
#[test]
fn there_is_no_reset_pin_unless_both_registers_say_so() {
    for pselreset in [[!0; 2], [P0_18, !0], [!0, P0_18], [P0_18 | 1 << 31; 2]] {
        let (mut mcu, _) = board(pselreset, Drive::Low);
        wait(&mut mcu, Time::from_us(10));
        assert!(!mcu.chip.held_in_reset());
        // It is a GPIO.
        mcu.set(0x5000_0748, 0);
        assert_eq!(mcu.get(0x5000_0510), 0);
    }
}

/// The only value of PIN is 18, and that of PORT 0.
#[test]
fn a_reset_pin_other_than_p0_18_is_a_fault() {
    let (mut mcu, _) = board([0x7FFF_FFD5; 2], Drive::HighZ);
    let text = mcu.run(10).unwrap_err().to_string();
    assert!(text.contains("a PSELRESET of another pin than P0.18"), "{text}");
}

/// The document does not say what its GPIO does. That it is an input is from
/// Adafruit's boot loader, which starts a program only if the pin is high.
#[test]
fn the_gpio_of_the_reset_pin_is_only_an_input() {
    let (mut mcu, _) = board([P0_18; 2], Drive::HighZ);
    mcu.run(10).unwrap();
    // PULL and SENSE of an input with a pull-up that waits for a low level.
    mcu.set(0x5000_0748, 3 << 2 | 3 << 16);
    assert_eq!(mcu.get(0x5000_0510), 1 << 18);
    let text = mcu.try_set(0x5000_0748, 1).unwrap_err().to_string();
    assert!(text.contains("which PSELRESET makes the reset pin"), "{text}");
}

#[test]
fn a_reset_pin_whose_level_nobody_knows_is_a_finding() {
    let (mut mcu, pin) = board([P0_18; 2], Drive::HighZ);
    wait(&mut mcu, Time::from_us(10));
    mcu.sim.drive(pin, Drive::Unknown);
    let text = mcu.run(100).unwrap_err().to_string();
    assert!(text.contains("nRESET") && text.contains("P0.18"), "{text}");
}
