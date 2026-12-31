//! Frames, suspend, resume and remote wake-up: sections 40.4.5 and 40.8.6.

use super::*;

/// Table 759: FRAME_INT "is set to 1 every millisecond". Table 752: FRAME_NR is
/// "the frame number of the last successfully received SOF".
#[test]
fn a_start_of_frame_interrupts_and_has_its_number() {
    let mut b = Usb::attached();
    let first = b.read(INFO) & 0x7FF;
    for n in 1..4 {
        b.write(INTSTAT, FRAME_INT);
        assert_eq!(b.read(INTSTAT), 0);
        b.wait(Time::from_ms(1));
        assert_eq!((b.read(INTSTAT), b.read(INFO) & 0x7FF), (FRAME_INT, first + n));
    }
}

/// Table 751: DSUS "is set to 1 when the device has not seen any activity on
/// its upstream port for more than 3 ms. It is reset to 0 on any activity."
/// DSUS_C "is set to 1 when the suspend bit toggles".
#[test]
fn an_idle_bus_is_suspended_until_the_host_resumes_it() {
    let mut b = Usb::attached();
    b.run(async |mut host| host.suspend().await);
    b.wait(Time::from_us(1900));
    assert_eq!((b.status(), b.interrupts()), (0, 0));
    b.wait(Time::from_us(1200));
    assert_eq!((b.status(), b.interrupts()), (DSUS | DSUS_C, DEV_INT));
    // "Writing a 1 never has an effect."
    b.write(DEVCMDSTAT, ON | DSUS | DSUS_C);
    assert_eq!(b.status(), DSUS);
    b.run(async |mut host| host.resume().await);
    assert_eq!((b.status(), b.interrupts()), (DSUS_C, DEV_INT));
    b.assert_clean();
}

/// A device on a bus that is suspended, for long enough to wake the host.
fn suspended() -> Usb {
    let mut b = Usb::attached();
    b.run(async |mut host| host.suspend().await);
    b.wait(Time::from_ms(6));
    b.write(DEVCMDSTAT, ON | DSUS | DSUS_C);
    b.write(INTSTAT, !0);
    b
}

/// Table 751: "When the device is suspended (Suspend bit DSUS = 1) and the
/// software writes a 0 to it, the device will generate a remote wake-up." By
/// USB 2.0 section 7.1.7.7 it drives K for 1 to 15 ms, and the host then for 20
/// ms.
#[test]
fn clearing_dsus_wakes_the_host() {
    let mut b = suspended();
    assert_eq!(b.b.level("USB0_DM"), Level::Low);
    b.write(DEVCMDSTAT, ON);
    b.wait(Time::from_us(10));
    assert_eq!(b.b.level("USB0_DM"), Level::High);
    assert_eq!(b.status(), DSUS_C);
    b.run(async |mut host| host.resumed().await);
    b.write(INTSTAT, !0);
    b.wait(Time::from_ms(2));
    assert_eq!(b.read(INTSTAT), FRAME_INT);
    b.assert_clean();
}

/// Table 751: "When the device is not connected or not suspended, writing a 0
/// has no effect." DSUS_C is set when "The device is disconnected".
#[test]
fn a_device_that_is_disconnected_wakes_nothing() {
    let mut b = suspended();
    // The host here has no pull-down on D+, and no model of a disconnect, which
    // it sees after 2 µs.
    b.b.0.sim.allow(FindingKind::FloatingInput);
    b.write(DEVCMDSTAT, ON & !DCON);
    b.wait(Time::from_us(1));
    assert_ne!(b.b.level("USB0_DM"), Level::High);
    assert_eq!((b.status(), b.interrupts()), (DSUS_C, DEV_INT));
}

/// USB 2.0 section 7.1.7.7: a device does not wake the host before the bus was
/// idle for 5 ms.
#[test]
fn a_wake_up_that_is_too_early_is_a_finding() {
    let mut b = Usb::attached();
    b.run(async |mut host| host.suspend().await);
    while b.status() & DSUS == 0 {
        b.wait(Time::from_us(10));
    }
    b.write(DEVCMDSTAT, ON);
    let fault = b.b.wait(Time::from_ms(1)).unwrap_err().to_string();
    assert!(fault.contains("TWTRSM"), "{fault}");
}

/// Section 40.4.5: "The assertion of the USB suspend signal indicates that
/// there was no activity on the USB bus for the last 3 ms", after which its
/// clock may stop. A stop before that is a mistake.
#[test]
fn the_clock_may_stop_only_while_the_bus_is_suspended() {
    let mut b = suspended();
    b.write(USB0CLKSEL, 7);
    b.wait(Time::from_ms(1));
    b.write(USB0CLKSEL, 3);
    b.wait(Time::from_ms(1));
    b.run(async |mut host| host.resume().await);
    assert_eq!(b.status(), DSUS_C);
    b.assert_clean();

    let mut b = Usb::attached();
    b.b.0.sim.allow(FindingKind::ClockStopped);
    b.write(USB0CLKSEL, 7);
    b.wait(Time::from_us(10));
    assert_eq!(b.b.findings(), [(FindingKind::ClockStopped, "USB0")]);
}
