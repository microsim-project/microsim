//! The watchdog of an ATtiny1614, whose clock's edges are 1/1024 s apart from
//! power-on. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::sim::Time;

use crate::xt::testing::{Bench, assert_fault, config};

const RSTFR: u32 = 0x40;
const WDRF: u8 = 1 << 3;
const CTRLA: u32 = 0x100;
const STATUS: u32 = 0x101;
const SYNCBUSY: u8 = 1;
const LOCK: u8 = 0x80;
const GPIOR0: u32 = 0x1C;

/// A chip that executes WDR once whenever GPIOR0 is 1, with the fuse WDTCFG
/// `fuse`.
fn chip(fuse: u8) -> Bench {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
        wait: sbis 0x1C, 0
            rjmp wait
            wdr
            cbi 0x1C, 0
            rjmp wait
        "
    );
    Bench::with(config().fuse("SUT", 0).fuse("WDTCFG", fuse), program)
}

/// Run to the time of `edges` edges of the watchdog's clock.
fn run_to(mcu: &mut Bench, edges: f64) {
    let time = Time::from_us((edges * 1e6 / 1024.0) as u64);
    assert!(mcu.advance_to(time).is_ok());
}

fn wdr(mcu: &mut Bench) {
    mcu.put(GPIOR0, 1).unwrap();
}

/// Whether the watchdog has reset the chip.
fn has_bitten(mcu: &mut Bench) -> bool {
    mcu.get(RSTFR) & WDRF != 0
}

/// Section 19.5.1: the period N counts 4 << N clocks. The write is synchronised
/// at the third edge after it.
#[test]
fn the_watchdog_resets_the_chip_after_its_period() {
    for (period, clocks) in [(1, 8.0), (2, 16.0), (5, 128.0), (0xB, 8192.0)] {
        let mut mcu = chip(0);
        run_to(&mut mcu, 0.5);
        mcu.put(CTRLA, period).unwrap();
        run_to(&mut mcu, 2.9 + clocks);
        assert!(!has_bitten(&mut mcu), "PERIOD {period}");
        run_to(&mut mcu, 3.1 + clocks);
        assert!(has_bitten(&mut mcu), "PERIOD {period}");
        assert_eq!(mcu.get(CTRLA), 0);
    }
}

/// Section 19.5.2: SYNCBUSY is set while CTRLA is synchronised. Section 19.3.6:
/// "Writing to WDT.CTRLA while SYNCBUSY=1 is not allowed."
#[test]
fn a_write_of_the_control_register_takes_time() {
    let mut mcu = chip(0);
    run_to(&mut mcu, 0.5);
    mcu.put(CTRLA, 9).unwrap();
    assert_eq!((mcu.get(CTRLA), mcu.get(STATUS)), (9, SYNCBUSY));
    assert_fault(&mcu.put(CTRLA, 0).unwrap_err(), "WDT", "SYNCBUSY");
    run_to(&mut mcu, 2.9);
    assert_eq!(mcu.get(STATUS), SYNCBUSY);
    run_to(&mut mcu, 3.1);
    assert_eq!(mcu.get(STATUS), 0);
    mcu.put(CTRLA, 0).unwrap();
    run_to(&mut mcu, 4000.0);
    assert!(!has_bitten(&mut mcu));
}

/// Section 19.3.3.1: "A new WDT time-out period will be started each time the
/// WDT is reset by WDR." Section 19.3.6: that needs two to three cycles.
#[test]
fn wdr_starts_the_period_again() {
    let mut mcu = chip(0);
    mcu.put(CTRLA, 1).unwrap();
    // On from 3, and over at 11.
    run_to(&mut mcu, 7.5);
    wdr(&mut mcu);
    // Synchronised at 10, so over at 18.
    run_to(&mut mcu, 17.9);
    assert!(!has_bitten(&mut mcu));
    run_to(&mut mcu, 18.1);
    assert!(has_bitten(&mut mcu));
}

/// Section 19.3.6: a WDR less than its synchronisation before the time-out
/// comes too late.
#[test]
fn a_wdr_just_before_the_time_out_is_too_late() {
    let mut mcu = chip(0);
    mcu.put(CTRLA, 1).unwrap();
    run_to(&mut mcu, 9.5);
    wdr(&mut mcu);
    run_to(&mut mcu, 11.1);
    assert!(has_bitten(&mut mcu));
}

/// Section 19.3.6: "Issuing a new WDR instruction while a WDR instruction is
/// being synchronized will be ignored."
#[test]
fn a_wdr_during_the_synchronisation_of_another_is_ignored() {
    let mut mcu = chip(0);
    mcu.put(CTRLA, 1).unwrap();
    for edge in [7.5, 9.5] {
        run_to(&mut mcu, edge);
        wdr(&mut mcu);
    }
    run_to(&mut mcu, 17.9);
    assert!(!has_bitten(&mut mcu));
    run_to(&mut mcu, 18.1);
    assert!(has_bitten(&mut mcu));
}

/// Section 19.3.3.2: a WDR in the closed window resets the chip. The first
/// window is closed after the first WDR, and the open one follows it.
#[test]
fn window_mode_has_a_closed_window_after_each_wdr() {
    let windowed = || {
        let mut mcu = chip(0);
        // 16 clocks closed, then 32 open.
        mcu.put(CTRLA, 0x23).unwrap();
        run_to(&mut mcu, 5.5);
        wdr(&mut mcu);
        // Synchronised at 8, so closed to 24 and open to 56.
        run_to(&mut mcu, 15.5);
        assert!(!has_bitten(&mut mcu));
        mcu
    };
    let mut early = windowed();
    wdr(&mut early);
    run_to(&mut early, 18.1);
    assert!(has_bitten(&mut early));

    let mut timely = windowed();
    run_to(&mut timely, 22.5);
    wdr(&mut timely);
    // At 25, so over at 73.
    run_to(&mut timely, 72.9);
    assert!(!has_bitten(&mut timely));
    run_to(&mut timely, 73.1);
    assert!(has_bitten(&mut timely));

    let mut late = windowed();
    run_to(&mut late, 55.9);
    assert!(!has_bitten(&mut late));
    run_to(&mut late, 56.1);
    assert!(has_bitten(&mut late));
}

/// Section 19.5.2: LOCK, once set, stays set, and keeps CTRLA.
#[test]
fn the_lock_keeps_the_control_register() {
    let mut mcu = chip(0);
    mcu.put(STATUS, LOCK).unwrap();
    mcu.put(STATUS, 0).unwrap();
    mcu.put(CTRLA, 1).unwrap();
    assert_eq!((mcu.get(CTRLA), mcu.get(STATUS)), (0, LOCK));
}

/// Section 19.3.1: with a period in FUSE.WDTCFG the watchdog is on from the
/// start, and locked.
#[test]
fn the_fuse_starts_the_watchdog_locked() {
    let mut mcu = chip(0x02);
    assert_eq!((mcu.get(CTRLA), mcu.get(STATUS)), (0x02, LOCK));
    run_to(&mut mcu, 15.9);
    assert!(!has_bitten(&mut mcu));
    run_to(&mut mcu, 16.1);
    assert!(has_bitten(&mut mcu));
}

/// Table 19-1: CTRLA is under Configuration Change Protection.
#[test]
fn the_control_register_takes_a_protected_write() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
            ldi r16, 0x0B
            ldi r17, 0xD8
            sts 0x100, r16
            lds r18, 0x100
            out 0x34, r17
            sts 0x100, r16
            lds r19, 0x100
            rjmp .-2
        "
    ));
    mcu.run_for(100);
    assert_eq!((mcu.r(18), mcu.r(19)), (0, 0x0B));
}

/// Section 19.3.4: "The WDT will continue to operate in any sleep mode where
/// the source clock is Active", which OSCULP32K is in power-down mode too
/// (section 11.3.2.2).
#[test]
fn the_watchdog_runs_in_power_down_mode() {
    let mut mcu = Bench::with(
        config().fuse("SUT", 0),
        avr_asm!(mcu = "attiny1614", "ldi r16, 5\n sts 0x50, r16\n sleep\n rjmp .-2"),
    );
    mcu.put(CTRLA, 1).unwrap();
    run_to(&mut mcu, 10.9);
    assert!(mcu.sleeps() && !has_bitten(&mut mcu));
    run_to(&mut mcu, 11.1);
    assert!(has_bitten(&mut mcu));
}

#[test]
fn what_the_datasheet_leaves_open_faults() {
    let mut mcu = chip(0);
    assert_fault(&mcu.put(CTRLA, 0x0C).unwrap_err(), "WDT", "reserved");
    assert_fault(&mcu.put(CTRLA, 0xC1).unwrap_err(), "WDT", "reserved");
    mcu.put(CTRLA, 5).unwrap();
    run_to(&mut mcu, 100.5);
    mcu.put(CTRLA, 1).unwrap();
    assert_fault(&mcu.fault(), "WDT", "over already");
}
