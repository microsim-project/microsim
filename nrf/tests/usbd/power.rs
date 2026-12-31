//! The supply of the USBD, enabling it, the pull-up and the bus's states.

use super::*;

/// Section 5.3.2: "When the USBD peripheral is enabled through the ENABLE
/// register, and VBUS is detected, the regulator is turned on." The event comes
/// after tUSBPWRRDY, 1 ms (section 5.3.8.6), and OUTPUTRDY is bit 1 of
/// USBREGSTATUS (section 5.3.7.13).
#[test]
fn the_regulator_is_ready_a_millisecond_after_the_usbd_is_enabled() {
    let mut b = Bench::new();
    b.wait(Time::from_ms(2));
    assert_eq!((b.mcu.get(USBPWRRDY), b.mcu.get(USBREGSTATUS)), (0, 1));
    b.mcu.set(ENABLE, 1);
    b.wait(Time::from_us(999));
    assert_eq!((b.mcu.get(USBPWRRDY), b.mcu.get(USBREGSTATUS)), (0, 1));
    b.wait(Time::from_us(2));
    assert_eq!((b.mcu.get(USBPWRRDY), b.mcu.get(USBREGSTATUS)), (1, 3));
    b.mcu.set(ENABLE, 0);
    b.wait(Time::from_us(1));
    assert_eq!(b.mcu.get(USBREGSTATUS), 1);
}

/// The regulator is also turned on by a VBUS that comes after ENABLE, and off
/// by one that goes.
#[test]
fn the_regulator_needs_a_supply_on_vbus() {
    let mut b = Bench::new();
    b.mcu.sim.source_set(b.vbus, Voltage::from_mv(0));
    b.mcu.set(ENABLE, 1);
    b.wait(Time::from_ms(2));
    assert_eq!((b.mcu.get(USBPWRRDY), b.mcu.get(USBREGSTATUS)), (0, 0));
    b.mcu.sim.source_set(b.vbus, Voltage::from_mv(5000));
    b.wait(Time::from_us(1001));
    assert_eq!((b.took(USBPWRRDY), b.mcu.get(USBREGSTATUS)), (true, 3));
    b.mcu.sim.source_set(b.vbus, Voltage::from_mv(0));
    b.wait(Time::from_us(1));
    assert_eq!(b.mcu.get(USBREGSTATUS), 0);
}

/// Section 6.35.4: the USBD tells by USBEVENT and READY, bit 11 of EVENTCAUSE,
/// that it is initialised, before POWER has USBPWRRDY. 4413_679 v1.4 section
/// 3.22: "this should take a few µs".
#[test]
fn the_usbd_is_ready_a_few_microseconds_after_it_is_enabled() {
    let mut b = Bench::new();
    b.mcu.set(INTENSET, 1 << 22);
    b.mcu.set(ENABLE, 1);
    assert_eq!([ENABLE, USBEVENT, EVENTCAUSE].map(|register| b.mcu.get(register)), [1, 0, 0]);
    b.wait(Time::from_us(10));
    assert_eq!([USBEVENT, EVENTCAUSE].map(|register| b.mcu.get(register)), [1, READY]);
    // The USBD has ID 39.
    assert!(b.mcu.requested(39));
    // "Write '1' to clear."
    b.mcu.set(EVENTCAUSE, !READY);
    assert_eq!(b.mcu.get(EVENTCAUSE), READY);
    b.mcu.set(EVENTCAUSE, READY);
    assert_eq!(b.mcu.get(EVENTCAUSE), 0);
    b.mcu.set(ENABLE, 0);
    assert_eq!(b.mcu.get(ENABLE), 0);
}

/// Section 6.35.12: registers and tasks "cannot be accessed [...] when USBD is
/// not enabled (using the ENABLE register) and ready (signalled by the READY
/// bit in EVENTCAUSE".
#[test]
fn tasks_and_registers_before_the_usbd_is_ready_are_a_fault() {
    for is_enabled in [false, true] {
        let mut b = Bench::new();
        b.mcu.set(ENABLE, is_enabled.into());
        for register in [USBADDR, BMREQUESTTYPE, SIZE_EPOUT0, USBPULLUP] {
            let fault = b.mcu.try_get(register).unwrap_err().to_string();
            assert!(fault.contains("enabled and ready"), "{fault}");
        }
        for register in [USBPULLUP, EP0STALL, STARTEPIN0] {
            let fault = b.refused(register, 1);
            assert!(fault.contains("enabled and ready"), "{fault}");
        }
        // nrfx's driver reads ISOSPLIT before it enables the USBD.
        assert_eq!(b.mcu.get(ISOSPLIT), 0);
        assert!(b.mcu.try_set(ISOSPLIT, 0x80).is_err());
        // The others can be accessed.
        b.mcu.set(EPIN0, RAM);
        assert_eq!([EPIN0, EVENTCAUSE, EPSTATUS].map(|register| b.mcu.get(register)), [RAM, 0, 0]);
    }
}

/// Table 62: the QFN48 has no D+ and D-.
#[test]
fn a_package_without_the_pins_of_the_usb_has_no_usbd() {
    let mut mcu = idle_of(Config::new(device()).part("nRF52840-QFAA-F"));
    assert!(mcu.pad("D+").is_err());
    let fault = mcu.try_set(ENABLE, 1).unwrap_err().to_string();
    assert!(fault.contains("USBD"), "{fault}");
}

/// Section 6.35.5: USBPULLUP connects the pull-up to D+. Section 6.35.3: "The
/// signal pins and the pull-up will operate only while VBUS is in its valid
/// voltage range, and USBD is enabled".
#[test]
fn the_pull_up_works_while_the_usbd_has_its_supply() {
    let mut b = Bench::new();
    b.mcu.set(ENABLE, 1);
    b.wait(Time::from_us(10));
    b.mcu.set(USBPULLUP, 1);
    b.wait(Time::from_us(10));
    assert_eq!(level(&b.mcu, "D+"), Level::Floating);
    b.wait(Time::from_ms(1));
    assert_eq!((level(&b.mcu, "D+"), level(&b.mcu, "D-")), (Level::High, Level::Low));
    b.mcu.set(USBPULLUP, 0);
    b.wait(Time::from_us(1));
    assert_eq!(level(&b.mcu, "D+"), Level::Floating);
    b.mcu.set(USBPULLUP, 1);
    b.wait(Time::from_us(1));
    assert_eq!(level(&b.mcu, "D+"), Level::High);
    b.mcu.sim.source_set(b.vbus, Voltage::from_mv(0));
    b.wait(Time::from_us(1));
    assert_eq!(level(&b.mcu, "D+"), Level::Floating);
    b.mcu.sim.source_set(b.vbus, Voltage::from_mv(5000));
    b.wait(Time::from_us(1100));
    assert_eq!(level(&b.mcu, "D+"), Level::High);
    b.mcu.set(ENABLE, 0);
    b.wait(Time::from_us(1));
    assert_eq!(level(&b.mcu, "D+"), Level::Floating);
}

/// Section 6.35.6: the USBD "automatically interprets a SE0 longer than
/// tUSB,DETRST as a USB reset", and tells of it by USBRESET. With the pull-up
/// disconnected there is no such event (section 6.35.5).
#[test]
fn a_reset_by_the_host_gives_usbreset() {
    for is_pulled_up in [false, true] {
        let mut b = Bench::ready();
        b.mcu.set(USBPULLUP, is_pulled_up.into());
        b.wait(Time::from_us(10));
        b.run(async |mut host| host.reset().await);
        assert_eq!(b.took(USBRESET), is_pulled_up);
        b.wait(Time::from_ms(2));
        assert_eq!(b.took(SOF), is_pulled_up);
    }
}

/// Section 6.35.7.1: "When no activity has been detected for longer than
/// tUSB,SUSPEND, the USBD generates the USBEVENT event with SUSPEND bit set in
/// register EVENTCAUSE", which is bit 8. Section 6.35.7.2: RESUME is bit 9.
#[test]
fn an_idle_bus_is_suspended_until_the_host_resumes_it() {
    let mut b = Bench::attached();
    assert!(!b.took(USBEVENT));
    b.run(async |mut host| host.suspend().await);
    b.wait(Time::from_ms(2));
    assert!(!b.took(USBEVENT));
    b.wait(Time::from_ms(2));
    assert_eq!((b.took(USBEVENT), b.mcu.get(EVENTCAUSE)), (true, 1 << 8));
    b.mcu.set(EVENTCAUSE, 1 << 8);
    b.run(async |mut host| host.resume().await);
    assert_eq!((b.took(USBEVENT), b.mcu.get(EVENTCAUSE)), (true, 1 << 9));
    b.assert_clean();
}

/// Write what the workaround for erratum 187 does before the USBD is enabled,
/// or with 0 after it.
fn workaround(b: &mut Bench, value: u32) {
    for (register, value) in [(0xC00, 0x9375), (0xD14, value), (0xC00, 0x9375)] {
        b.mcu.set(0x4006_E000 + register, value);
    }
}

/// 4413_679 v1.4 section 3.22, erratum 187: "After writing to NRF_USBD->ENABLE,
/// no EVENTS_USBEVENT is triggered" if the "Most recent reset type is soft
/// reset".
#[test]
fn enabling_the_usbd_after_a_soft_reset_needs_the_workaround() {
    let mut b = Bench::new();
    b.mcu.reset(Reset::Software).unwrap();
    b.wait(Time::from_us(1));
    let fault = b.refused(ENABLE, 1);
    assert!(fault.contains("erratum 187"), "{fault}");

    workaround(&mut b, 3);
    b.mcu.set(ENABLE, 1);
    b.wait(Time::from_us(10));
    assert_eq!(b.mcu.get(EVENTCAUSE), READY);
    workaround(&mut b, 0);
    b.mcu.reset(Reset::External).unwrap();
    b.wait(Time::from_us(1));
    b.mcu.set(ENABLE, 1);
}

/// 4413_679 v1.4 section 3.14: the workaround for erratum 171 looks at whether
/// the first register reads as 0 before it writes the key.
#[test]
fn the_registers_of_the_workarounds_take_only_what_those_write() {
    let mut b = Bench::new();
    let [lock, power_up] = [0x4006_EC00, 0x4006_EC14];
    assert!(b.mcu.try_set(power_up, 0xC0).is_err());
    assert_eq!(b.mcu.get(lock), 0);
    b.mcu.set(lock, 0x9375);
    assert_ne!(b.mcu.get(lock), 0);
    b.mcu.set(power_up, 0xC0);
    b.mcu.set(power_up, 0);
    assert!(b.mcu.try_set(power_up, 1).is_err());
    assert!(b.mcu.try_get(power_up).is_err());
    b.mcu.set(lock, 0x9375);
    assert_eq!(b.mcu.get(lock), 0);
    assert!(b.mcu.try_set(lock, 1).is_err());
}

/// Section 3.12, erratum 166: what the workaround writes after the USBD is
/// enabled.
#[test]
fn the_registers_of_erratum_166_take_what_its_workaround_writes() {
    let mut b = Bench::ready();
    b.mcu.set(USBD + 0x800, 0x7E3);
    b.mcu.set(USBD + 0x804, 0x40);
    assert!(b.mcu.try_set(USBD + 0x800, 0x7B6).is_err());
    assert!(b.mcu.try_set(USBD + 0x804, 0x42).is_err());
}

/// Section 3.30, erratum 199: what the workaround writes around a transfer.
#[test]
fn the_register_of_erratum_199_takes_what_its_workaround_writes() {
    let mut b = Bench::ready();
    b.mcu.set(USBD + 0xC1C, 0x82);
    b.mcu.set(USBD + 0xC1C, 0);
    assert!(b.mcu.try_set(USBD + 0xC1C, 1).is_err());
}
