//! The WDT. 4413_417 v1.11 section 6.36.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, idle, wait};

const WDT: u32 = 0x4001_0000;
const START: u32 = WDT;
const TIMEOUT: u32 = WDT + 0x100;
const INTENSET: u32 = WDT + 0x304;
const RUNSTATUS: u32 = WDT + 0x400;
const REQSTATUS: u32 = WDT + 0x404;
const CRV: u32 = WDT + 0x504;
const RREN: u32 = WDT + 0x508;
const CONFIG: u32 = WDT + 0x50C;

const fn rr(n: u32) -> u32 {
    WDT + 0x600 + 4 * n
}

const RELOAD: u32 = 0x6E52_4635;

const LFCLKSTART: u32 = 0x4000_0008;
const LFCLKSTOP: u32 = 0x4000_000C;
const LFCLKSTARTED: u32 = 0x4000_0104;
const LFCLKRUN: u32 = 0x4000_0414;
const LFCLKSTAT: u32 = 0x4000_0418;
const LFCLKSRC: u32 = 0x4000_0518;
const RESETREAS: u32 = 0x4000_0400;
/// DOG and SREQ of RESETREAS.
const DOG: u32 = 1 << 1;
const SREQ: u32 = 1 << 2;

/// A period of the LFCLK.
const PERIOD: Time = Time::from_ns(30_518);

/// A chip whose watchdog has a CRV of `crv` and is started, with the LFCLK
/// running from the high frequency clock.
fn started(crv: u32) -> Standalone {
    let mut mcu = idle();
    mcu.set(LFCLKSRC, 2);
    mcu.set(LFCLKSTART, 1);
    mcu.set(RESETREAS, u32::MAX);
    mcu.set(CRV, crv);
    mcu.set(START, 1);
    mcu
}

/// Let `periods` of the LFCLK pass.
fn periods(mcu: &mut Standalone, periods: u64) {
    wait(mcu, PERIOD * periods);
}

/// Section 6.36: "timeout [s] = ( CRV + 1 ) / 32768", and section 6.36.3: "A
/// TIMEOUT event will automatically lead to a watchdog reset."
#[test]
fn a_timeout_resets_the_chip() {
    for crv in [15, 99, 32_767] {
        let mut mcu = started(crv);
        assert_eq!([mcu.get(RUNSTATUS), mcu.get(REQSTATUS)], [1, 1]);
        periods(&mut mcu, u64::from(crv) - 1);
        assert_eq!([mcu.get(RUNSTATUS), mcu.get(RESETREAS)], [1, 0]);
        periods(&mut mcu, 3);
        assert_eq!([mcu.get(RUNSTATUS), mcu.get(RESETREAS)], [0, DOG]);
        assert_eq!([mcu.get(CRV), mcu.get(TIMEOUT)], [u32::MAX, 0]);
    }
}

/// Section 6.36.3: "If the watchdog is configured to generate an interrupt on
/// the TIMEOUT event, the watchdog reset will be postponed with two 32.768 kHz
/// clock cycles", and "will always be effectuated."
#[test]
fn an_interrupt_postpones_the_reset() {
    let mut mcu = started(20);
    mcu.set(INTENSET, 1);
    while mcu.get(TIMEOUT) == 0 {
        wait(&mut mcu, Time::from_ns(100));
    }
    let timeout = mcu.now();
    assert!(mcu.requested(16));
    mcu.set(rr(0), RELOAD);
    mcu.set(TIMEOUT, 0);
    while mcu.get(RESETREAS) == 0 {
        wait(&mut mcu, Time::from_ns(100));
    }
    let postponed = mcu.now() - timeout;
    assert!(postponed > PERIOD * 2 - Time::from_us(1), "{postponed}");
    assert!(postponed < PERIOD * 2 + Time::from_us(1), "{postponed}");
}

/// Section 6.36.1: "To reload the watchdog counter, the special value
/// 0x6E524635 needs to be written to all enabled reload registers."
#[test]
fn all_enabled_registers_have_to_request_a_reload() {
    let mut mcu = idle();
    mcu.set(RREN, 0b1000_0101);
    mcu.set(CRV, 99);
    mcu.set(START, 1);
    periods(&mut mcu, 40);
    for _ in 0..5 {
        periods(&mut mcu, 60);
        assert_eq!(mcu.get(REQSTATUS), 0b1000_0101);
        mcu.set(rr(0), RELOAD);
        assert_eq!(mcu.get(REQSTATUS), 0b1000_0100);
        // One that is not enabled, and another value.
        mcu.set(rr(1), RELOAD);
        mcu.set(rr(2), RELOAD + 1);
        mcu.set(rr(7), RELOAD);
        assert_eq!(mcu.get(REQSTATUS), 0b100);
        mcu.set(rr(2), RELOAD);
        assert_eq!(mcu.get(REQSTATUS), 0b1000_0101);
    }
    assert_eq!(mcu.get(RUNSTATUS), 1);
    mcu.set(rr(0), RELOAD);
    mcu.set(rr(2), RELOAD);
    periods(&mut mcu, 102);
    assert_eq!(mcu.get(RUNSTATUS), 0);
}

/// Section 6.36.3: "After it is started, the watchdog's configuration registers
/// [...] will be blocked for further configuration."
#[test]
fn a_running_watchdog_cannot_be_changed() {
    let mut mcu = started(50);
    for (register, value) in [(CRV, 1000), (RREN, 3), (CONFIG, 9)] {
        let before = mcu.get(register);
        mcu.set(register, value);
        assert_eq!(mcu.get(register), before);
    }
}

/// Section 5.3.6.8: a soft reset resets the peripherals but not the WDT, which
/// the pin and the supply do.
#[test]
fn the_watchdog_survives_a_soft_reset() {
    let mut mcu = started(99);
    mcu.set(INTENSET, 1);
    periods(&mut mcu, 50);
    mcu.reset(Reset::Software).unwrap();
    assert_eq!([mcu.get(RUNSTATUS), mcu.get(CRV), mcu.get(INTENSET)], [1, 99, 1]);
    periods(&mut mcu, 48);
    assert_eq!(mcu.get(RESETREAS), SREQ);
    periods(&mut mcu, 6);
    assert_eq!([mcu.get(RUNSTATUS), mcu.get(RESETREAS)], [0, SREQ | DOG]);

    for cause in [Reset::External, Reset::PowerOn] {
        let mut mcu = started(99);
        mcu.reset(cause).unwrap();
        assert_eq!([RUNSTATUS, CRV, LFCLKSTAT].map(|at| mcu.get(at)), [0, u32::MAX, 0]);
    }
}

/// Section 6.36: "When started, the watchdog will automatically force the
/// 32.768 kHz RC oscillator on as long as no other 32.768 kHz clock source is
/// running", which takes tSTART_LFRC, 1 ms.
#[test]
fn the_watchdog_starts_the_low_frequency_clock() {
    let mut mcu = idle();
    mcu.set(CRV, 100);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(990));
    assert_eq!(mcu.get(LFCLKSTAT), 0);
    wait(&mut mcu, Time::from_us(20));
    // STATE, with the RC oscillator as SRC.
    assert_eq!([mcu.get(LFCLKSTAT), mcu.get(LFCLKRUN)], [1 << 16, 0]);
    // Firmware can start and stop it too.
    mcu.set(LFCLKSTART, 1);
    assert_eq!([mcu.get(LFCLKSTARTED), mcu.get(LFCLKRUN)], [1, 1]);
    mcu.set(LFCLKSTOP, 1);
    assert_eq!(mcu.get(LFCLKSTAT), 1 << 16);
    periods(&mut mcu, 98);
    assert_eq!(mcu.get(RUNSTATUS), 1);
    periods(&mut mcu, 4);
    assert_eq!([mcu.get(RUNSTATUS), mcu.get(LFCLKSTAT)], [0, 0]);
}

/// What the document does not define, and what has no model.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    for (register, value) in
        [(CRV, 14), (RREN, 0x100), (CONFIG, 2), (rr(0), RELOAD), (RUNSTATUS, 0), (REQSTATUS, 0)]
    {
        assert!(idle().try_set(register, value).is_err(), "{register:#x}");
    }
    assert!(idle().try_get(rr(0)).is_err());
    assert!(started(100).try_set(START, 1).is_err());
    let mut mcu = idle();
    mcu.set(CONFIG, 0);
    let fault = mcu.try_set(START, 1).unwrap_err().to_string();
    assert!(fault.contains("sleeps"), "{fault}");
}
