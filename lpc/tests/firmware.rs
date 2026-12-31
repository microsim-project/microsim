//! Firmware written with NXP's MCUXpresso SDK, whose start-up code and drivers
//! run unchanged. `firmware/build.sh` builds it.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::Bench;

/// Pressing the button `button` for 10 ms.
fn press(b: &mut Bench, button: DriverId) {
    b.drive(button, Drive::Low);
    b.wait(Time::from_ms(10)).unwrap();
    b.drive(button, Drive::HighZ);
    b.wait(Time::from_ms(10)).unwrap();
}

/// `firmware/blink.c`: the clock driver has the core run at 96 MHz, and SysTick
/// toggles PIO1_6 every 50 ms.
#[test]
fn firmware_with_the_sdk_blinks_a_pin() {
    let mut b = Bench::running(include_bytes!("firmware/blink.elf"));
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(["PIO1_6", "PIO1_7", "PIO1_4"].map(|pad| b.level(pad)), [Level::High; 3]);
    for n in 0..4 {
        b.wait(Time::from_ms(48)).unwrap();
        assert_eq!(b.level("PIO1_6") == Level::High, n % 2 == 0, "before tick {n}");
        b.wait(Time::from_ms(2)).unwrap();
        assert_eq!(b.level("PIO1_6") == Level::Low, n % 2 == 0, "after tick {n}");
    }
    assert_eq!(b.findings(), []);
}

/// `firmware/blink.c`: the drivers of the PINT and the GINT call the program
/// back when a button is pressed, and when two are.
#[test]
fn firmware_with_the_sdk_has_interrupts_of_its_buttons() {
    let mut b = Bench::running(include_bytes!("firmware/blink.elf"));
    let [user, wake] = ["PIO1_9", "PIO1_18"].map(|pad| b.driver_add(pad));
    b.wait(Time::from_ms(1)).unwrap();
    for level in [Level::Low, Level::High] {
        press(&mut b, user);
        assert_eq!(b.level("PIO1_4"), level);
    }
    press(&mut b, wake);
    assert_eq!(b.level("PIO1_7"), Level::High);
    b.drive(wake, Drive::Low);
    press(&mut b, user);
    assert_eq!(b.level("PIO1_7"), Level::Low);
    assert_eq!(b.findings(), []);
}
