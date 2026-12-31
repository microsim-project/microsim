//! Suspend, resume and remote wake-up. 4413_417 v1.11 section 6.35.7.

use super::*;

const SUSPEND: u32 = 1 << 8;
const RESUME: u32 = 1 << 9;
const USBWUALLOWED: u32 = 1 << 10;

/// The states of DPDMVALUE.
const DPDM_RESUME: u32 = 1;
const DPDM_J: u32 = 2;
const DPDM_K: u32 = 4;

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

/// A device on a bus that has just been suspended, whose event is cleared, and
/// that is in low power mode if `is_low`.
fn suspended(is_low: bool) -> Bench {
    let mut b = Bench::attached();
    b.run(async |mut host| host.suspend().await);
    while !b.took(USBEVENT) {
        b.wait(Time::from_us(10));
    }
    b.mcu.set(EVENTCAUSE, SUSPEND);
    if is_low {
        b.mcu.set(LOWPOWER, 1);
    }
    b
}

/// How long it takes until the bus is in the K state, or no longer in it.
fn until_k(b: &mut Bench, is_k: bool) -> Time {
    let start = b.mcu.now();
    while (level(&b.mcu, "D-") == Level::High) != is_k {
        assert!(b.mcu.now() - start < Time::from_ms(50));
        b.wait(Time::from_us(1));
    }
    b.mcu.now() - start
}

/// Section 6.35.12: the tasks and some of the registers cannot be accessed
/// "when USBD is in low power mode while the USB bus is suspended".
#[test]
fn low_power_mode_takes_registers_away_while_the_bus_is_suspended() {
    let mut b = suspended(true);
    assert_eq!(b.mcu.get(LOWPOWER), 1);
    for register in [USBADDR, BMREQUESTTYPE, EPINEN, DTOGGLE, HALTED_IN] {
        let fault = b.mcu.try_get(register).unwrap_err().to_string();
        assert!(fault.contains("low power mode"), "{fault}");
    }
    let fault = b.refused(DPDMDRIVE, 1);
    assert!(fault.contains("low power mode"), "{fault}");
    assert_eq!((b.mcu.get(EPDATASTATUS), b.mcu.get(ENABLE)), (0, 1));

    b.run(async |mut host| host.resume().await);
    assert_eq!(b.mcu.get(EVENTCAUSE), RESUME);
    assert_eq!(b.mcu.get(USBADDR), 0);
    b.assert_clean();
}

/// Section 6.35.7.3: "Upon writing the ForceNormal in register LOWPOWER, a
/// USBEVENT event is generated with the USBWUALLOWED bit set in register
/// EVENTCAUSE."
#[test]
fn leaving_low_power_mode_gives_usbwuallowed() {
    let mut b = suspended(true);
    b.mcu.set(LOWPOWER, 0);
    assert!(b.mcu.try_get(USBADDR).is_err());
    b.wait(Time::from_us(10));
    assert_eq!((b.took(USBEVENT), b.mcu.get(EVENTCAUSE)), (true, USBWUALLOWED));
    assert_eq!((b.mcu.get(LOWPOWER), b.mcu.get(USBADDR)), (0, 0));
    b.mcu.set(LOWPOWER, 0);
    b.wait(Time::from_us(10));
    assert!(!b.took(USBEVENT));
}

/// Section 6.35.7.1: the HFXO "may be disabled by software during the USB
/// suspend". The end of the suspend is heard without it.
#[test]
fn a_suspended_device_hears_a_resume_without_the_hfxo() {
    let mut b = suspended(true);
    b.mcu.set(HFCLKSTOP, 1);
    b.run(async |mut host| host.resume().await);
    assert_eq!((b.took(USBEVENT), b.mcu.get(EVENTCAUSE)), (true, RESUME));
    b.assert_clean();
}

/// Section 6.35.13.92: Resume drives K "for a timing preset in hardware (50 μs
/// or 5 ms, depending on bus state)", and section 6.35.7.3: it "postpones the
/// RESUME state" until TWTRSM after the bus went idle, which is 5 ms by USB 2.0
/// section 7.1.7.7. The host then resumes the bus.
#[test]
fn resume_wakes_the_host_once_the_bus_was_idle_for_5_ms() {
    let mut b = suspended(true);
    b.mcu.set(LOWPOWER, 0);
    b.wait(Time::from_us(10));
    b.mcu.set(DPDMVALUE, DPDM_RESUME);
    assert_eq!(b.mcu.get(DPDMVALUE), DPDM_RESUME);
    b.mcu.set(DPDMDRIVE, 1);
    b.took(SOF);
    // SUSPEND came after 3 ms.
    let idle = until_k(&mut b, true);
    assert!((Time::from_us(1950)..Time::from_us(2010)).contains(&idle), "{idle}");
    // The host drives K for at least 20 ms.
    let k = until_k(&mut b, false);
    assert!(k > Time::from_ms(20), "{k}");
    b.run(async |mut host| host.resumed().await);
    b.wait(Time::from_ms(2));
    assert!(b.took(SOF));
    assert_eq!(b.mcu.get(EVENTCAUSE), USBWUALLOWED);
    b.assert_clean();
}

/// Section 6.35.7.3: "the J or K state is maintained until a DPDMNODRIVE task
/// is triggered". TDRSMUP is 1 to 15 ms by USB 2.0 section 7.1.7.7.
#[test]
fn k_is_driven_until_dpdmnodrive() {
    for (span, is_allowed) in [(Time::from_ms(10), true), (Time::from_ms(16), false)] {
        let mut b = suspended(false);
        b.wait(Time::from_ms(3));
        b.mcu.set(DPDMVALUE, DPDM_K);
        b.mcu.set(DPDMDRIVE, 1);
        assert!(until_k(&mut b, true) < Time::from_us(3));
        // "will only be captured and used when the DPDMDRIVE task is
        // triggered".
        b.mcu.set(DPDMVALUE, 0);
        b.wait(span);
        let result = b.mcu.try_set(DPDMNODRIVE, 1).map_err(|fault| fault.to_string());
        if is_allowed {
            result.unwrap();
            b.run(async |mut host| host.resumed().await);
        } else {
            assert!(result.unwrap_err().contains("TDRSMUP"));
        }
    }
}

/// Section 6.35.7.3: "The device shall ensure that it does not initiate a
/// remote wake-up request before TWTRSM", which K leaves to firmware.
#[test]
fn k_before_the_bus_was_idle_for_5_ms_is_a_finding() {
    let mut b = suspended(false);
    b.mcu.set(DPDMVALUE, DPDM_K);
    b.mcu.set(DPDMDRIVE, 1);
    let end = b.mcu.now() + Time::from_ms(2);
    let fault = b.mcu.advance_to(end).unwrap_err().to_string();
    assert!(fault.contains("TWTRSM"), "{fault}");
}

/// A host that resumes or resets the bus while Resume is postponed gets no
/// wake-up.
#[test]
fn a_postponed_resume_ends_with_the_suspend() {
    let mut b = suspended(false);
    b.mcu.set(DPDMVALUE, DPDM_RESUME);
    b.mcu.set(DPDMDRIVE, 1);
    b.run(async |mut host| host.resume().await);
    b.wait(Time::from_ms(10));
    assert_eq!((level(&b.mcu, "D-"), b.mcu.get(EVENTCAUSE)), (Level::Low, RESUME));
    b.assert_clean();
}

/// Section 6.35.7.3: "To do so, the HFXO needs to be enabled first."
#[test]
fn a_wake_up_that_the_document_does_not_have_is_a_fault() {
    let mut b = suspended(false);
    assert!(b.refused(LOWPOWER, 2).contains("reserved value"));
    assert!(b.refused(DPDMVALUE, 3).contains("reserved value"));
    assert!(b.refused(DPDMDRIVE, 1).contains("without a state"));
    b.mcu.set(DPDMVALUE, DPDM_J);
    assert!(b.refused(DPDMDRIVE, 1).contains("driving J"));
    b.mcu.set(DPDMVALUE, DPDM_RESUME);
    b.mcu.set(HFCLKSTOP, 1);
    assert!(b.refused(DPDMDRIVE, 1).contains("HFXO"));

    let mut b = Bench::attached();
    b.mcu.set(DPDMVALUE, DPDM_RESUME);
    assert!(b.refused(DPDMDRIVE, 1).contains("not suspended"));
}
