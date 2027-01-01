//! The WDT. 4413_417 v1.11 section 6.36.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, chip, idle, wait};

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
    started_with(crv, 1)
}

/// The same with `config` in CONFIG.
fn started_with(crv: u32, config: u32) -> Standalone {
    let mut mcu = idle();
    mcu.set(LFCLKSRC, 2);
    mcu.set(LFCLKSTART, 1);
    mcu.set(RESETREAS, u32::MAX);
    mcu.set(CRV, crv);
    mcu.set(CONFIG, config);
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

/// Starts TIMER4, which wakes the core with its interrupt after 1 ms, and then
/// every 2 ms. Each time the core stays awake for 1 ms, which it tells by
/// COMPARE[1].
const SLEEPS_HALF_THE_TIME: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .org 4 * (16 + 27)
        .word handler
        .org 0x100
        .thumb_func
    main:
        ldr r0, =0x4001B000
        movs r1, #1
        ldr r2, =2000
        str r2, [r0, #0x540] @ CC[0]
        lsrs r2, #1
        str r2, [r0, #0x544] @ CC[1]
        str r1, [r0, #0x200] @ SHORTS: COMPARE0_CLEAR
        movs r2, #3
        str r2, [r0, #0x508] @ BITMODE
        movs r2, #1 << 17
        str r2, [r0, #0x304] @ INTENSET: COMPARE[1]
        ldr r2, =0xE000E100
        movs r3, #1 << 27
        str r3, [r2]
        str r1, [r0] @ START
    sleep:
        wfi
        b sleep
        .thumb_func
    handler:
        movs r2, #0
        str r2, [r0, #0x140] @ EVENTS_COMPARE[0]
    awake:
        ldr r2, [r0, #0x140]
        cmp r2, #0
        beq awake
        movs r2, #0
        str r2, [r0, #0x144]
        ldr r2, [r0, #0x144]
        bx lr
    "
);

/// Section 6.36.2: "By default, the watchdog will be active counting down the
/// down-counter while the CPU is sleeping and when it is halted by the
/// debugger. It is possible to configure the watchdog to automatically pause
/// while the CPU is sleeping". SLEEP is bit 0 of CONFIG.
#[test]
fn the_watchdog_can_pause_while_the_core_sleeps() {
    for (sleep, after) in [(1, 32), (0, 64)] {
        let mut mcu = chip();
        mcu.load(&elf_parse(SLEEPS_HALF_THE_TIME, EM_ARM).unwrap()).unwrap();
        mcu.advance_to(Time::from_us(10)).unwrap();
        for (register, value) in
            [(LFCLKSRC, 2), (LFCLKSTART, 1), (CONFIG, sleep), (CRV, 1048), (START, 1)]
        {
            mcu.set(register, value);
        }
        // 1049 periods are 32.01 ms.
        wait(&mut mcu, Time::from_us(after * 1000 - 300));
        assert_eq!([mcu.get(RUNSTATUS), mcu.get(RESETREAS)], [1, 0], "SLEEP {sleep}");
        wait(&mut mcu, Time::from_us(1600));
        assert_eq!(mcu.get(RESETREAS), DOG, "SLEEP {sleep}");
    }
}

/// Sleeps after power-on, and stays awake after a soft reset.
const SLEEPS_ONCE: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r0, =0x40000400 @ RESETREAS
        ldr r1, [r0]
        cmp r1, #0
        bne .
    sleep:
        wfi
        b sleep
    "
);

/// A soft reset wakes the core, and the counter goes on from where it paused.
#[test]
fn a_paused_watchdog_goes_on_after_a_soft_reset() {
    let mut mcu = chip();
    mcu.load(&elf_parse(SLEEPS_ONCE, EM_ARM).unwrap()).unwrap();
    mcu.advance_to(Time::from_us(10)).unwrap();
    for (register, value) in [(LFCLKSRC, 2), (LFCLKSTART, 1), (CONFIG, 0), (CRV, 99), (START, 1)] {
        mcu.set(register, value);
    }
    wait(&mut mcu, Time::from_ms(100));
    assert_eq!([mcu.get(RUNSTATUS), mcu.get(RESETREAS)], [1, 0]);
    mcu.reset(Reset::Software).unwrap();
    // The LFRC may have to start again, which takes 1 ms, 33 periods.
    periods(&mut mcu, 95);
    assert_eq!([mcu.get(RUNSTATUS), mcu.get(RESETREAS)], [1, SREQ]);
    periods(&mut mcu, 45);
    assert_eq!([mcu.get(RUNSTATUS), mcu.get(RESETREAS)], [0, SREQ | DOG]);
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

/// What the document does not define.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    for (register, value) in [(RREN, 0x100), (CONFIG, 2), (RUNSTATUS, 0), (REQSTATUS, 0)] {
        assert!(idle().try_set(register, value).is_err(), "{register:#x}");
    }
    assert!(idle().try_get(rr(0)).is_err());
}

/// The document does not define it. On an nRF52840-QIAA-D the watchdog with a
/// second START half way still gave its reset a timeout after the first.
#[test]
fn a_second_start_does_not_reload_the_counter() {
    let mut mcu = started(100);
    periods(&mut mcu, 50);
    mcu.set(START, 1);
    periods(&mut mcu, 49);
    assert_eq!(mcu.get(RUNSTATUS), 1);
    periods(&mut mcu, 5);
    assert_eq!([mcu.get(RUNSTATUS), mcu.get(RESETREAS)], [0, DOG]);
}

/// Section 6.36.4.7 has CRV from 0xF on. On an nRF52840-QIAA-D a 5 reads back
/// as 15, and the reset came after about 600 µs.
#[test]
fn a_reload_value_below_15_becomes_15_and_is_a_finding() {
    let mut mcu = idle();
    mcu.sim.allow(FindingKind::Undocumented);
    mcu.set(CRV, 15);
    assert!(mcu.sim.findings().is_empty());
    mcu.set(CRV, 5);
    assert_eq!(mcu.get(CRV), 15);
    assert_eq!(mcu.sim.findings()[0].by, "a CRV below 15");
}

/// The document does not define it. On an nRF52840-QIAA-D REQSTATUS still has
/// the request open then.
#[test]
fn a_reload_request_before_the_start_does_nothing_and_is_a_finding() {
    let mut mcu = idle();
    mcu.sim.allow(FindingKind::Undocumented);
    mcu.set(rr(0), RELOAD);
    assert_eq!([mcu.get(REQSTATUS), mcu.get(RUNSTATUS)], [1, 0]);
    assert_eq!(mcu.sim.findings()[0].by, "a reload request to a WDT that does not run");
}
