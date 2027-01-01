//! The RP2350's resets by the watchdog and by the RUN pin.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Standalone, Stop};

use crate::rp2350::{SET, asm, chip, in_peripheral, unmodelled, with, x};
use crate::rp2350_gpio::host_add;

const WATCHDOG: u32 = 0x400D_8000;
const CTRL: u32 = WATCHDOG;
const LOAD: u32 = WATCHDOG + 0x04;
const REASON: u32 = WATCHDOG + 0x08;
const SCRATCH0: u32 = WATCHDOG + 0x0C;
const TRIGGER: u32 = 1 << 31;
const ENABLE: u32 = 1 << 30;

const PSM_WDSEL: u32 = 0x4001_8008;
/// The stages of table 564.
const OTP_STAGE: u32 = 1 << 1;
const ROSC_STAGE: u32 = 1 << 2;
const RESETS_STAGE: u32 = 1 << 4;
const CLOCKS_STAGE: u32 = 1 << 5;
const PROC0_STAGE: u32 = 1 << 23;
/// All of them.
const ALL: u32 = 0x1FF_FFFF;

const RESET: u32 = 0x4002_0000;
const RESETS_WDSEL: u32 = 0x4002_0004;
const ALL_HELD: u32 = 0x1FFF_FFFF;

const TICKS_WATCHDOG_CTRL: u32 = 0x4010_8030;
const TICKS_WATCHDOG_CYCLES: u32 = 0x4010_8034;

const ROSC_DIV: u32 = 0x400E_8014;
const CLK_REF_DIV: u32 = 0x4001_0034;
const CLK_SYS_DIV: u32 = 0x4001_0040;

const SW_LOCK3: u32 = 0x4012_000C;
const OTP_BOOTDIS: u32 = 0x4012_0160;

/// A chip in a loop, whose watchdog has a tick each microsecond, 11 cycles of
/// the ring oscillator.
fn ticking() -> Standalone {
    let mut mcu = with(asm!("1: addi a0, a0, 1\nj 1b"));
    mcu.write(TICKS_WATCHDOG_CYCLES, Word, 11).unwrap();
    mcu.write(TICKS_WATCHDOG_CTRL, Word, 1).unwrap();
    mcu
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

/// Run the chip for `us` microseconds.
fn run(mcu: &mut Standalone, us: u64) {
    let until = mcu.now() + Time::from_us(us);
    mcu.advance_to(until).unwrap();
}

/// Have the watchdog of `mcu` reset what `wdsel` selects.
fn trigger(mcu: &mut Standalone, wdsel: u32) {
    mcu.write(PSM_WDSEL, Word, wdsel).unwrap();
    // As the Pico SDK does (section 12.9.6.1).
    mcu.write(CTRL + SET, Word, TRIGGER).unwrap();
    run(mcu, 2);
    assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Watchdog));
}

/// Tables 1359 to 1362: the PAUSE bits, 26 to 24 of CTRL, reset to 1, and all
/// else to 0. LOAD has the type WF.
#[test]
fn the_watchdog_starts_paused_with_no_reason() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, CTRL), 0x0700_0000);
    assert_eq!(read(&mut mcu, REASON), 0);
    for register in 0..8 {
        let scratch = SCRATCH0 + 4 * register;
        assert_eq!(read(&mut mcu, scratch), 0);
        mcu.write(scratch, Word, 0xB007_C0D3 + register).unwrap();
        assert_eq!(read(&mut mcu, scratch), 0xB007_C0D3 + register);
    }
    let what = "a read of a write-only register";
    assert_eq!(unmodelled(mcu.read(LOAD, Word)), ("WATCHDOG".into(), what));
}

/// Section 12.9.2: "the watchdog instead takes a tick input from the
/// system-level ticks block". The RP2040's TICK is not there.
#[test]
fn the_watchdog_has_no_tick_generator_of_its_own() {
    let stopped = in_peripheral(chip().read(WATCHDOG + 0x2C, Word));
    let fault = PeripheralFault::NoModel { register: None, offset: 0x2C };
    assert_eq!(stopped, ("WATCHDOG".into(), fault));
}

/// Table 1359: TIME "Indicates the time in usec before a watchdog reset will be
/// triggered", and table 1358: "The maximum setting is 0xffffff which
/// corresponds to approximately 16 seconds". So a tick takes off 1.
#[test]
fn the_counter_loses_one_at_each_tick_while_it_is_enabled() {
    let mut mcu = ticking();
    mcu.write(LOAD, Word, 0xFF00_0000 | 1000).unwrap();
    run(&mut mcu, 50);
    assert_eq!(read(&mut mcu, CTRL) & 0xFF_FFFF, 1000);
    mcu.write(CTRL, Word, ENABLE).unwrap();
    run(&mut mcu, 100);
    assert!(read(&mut mcu, CTRL).abs_diff(ENABLE | 900) <= 1);
    mcu.write(TICKS_WATCHDOG_CTRL, Word, 0).unwrap();
    let before = read(&mut mcu, CTRL);
    run(&mut mcu, 100);
    assert_eq!(read(&mut mcu, CTRL), before);
}

/// Section 12.9.1: it can "reset selected components when it reaches zero".
/// Table 1361: TIMER is bit 0 of REASON. Section 7.5.1: every peripheral is
/// held in reset again. Section 12.9.5: the scratch registers "store
/// information between soft resets of the chip".
#[test]
fn the_watchdog_resets_the_chip_when_its_counter_reaches_zero() {
    let mut mcu = ticking();
    mcu.write(RESET, Word, 0).unwrap();
    mcu.write(SCRATCH0, Word, 0x1234_5678).unwrap();
    mcu.write(PSM_WDSEL, Word, ALL).unwrap();
    mcu.write(LOAD, Word, 100).unwrap();
    mcu.write(CTRL, Word, ENABLE).unwrap();
    run(&mut mcu, 98);
    assert_eq!(mcu.chip.last_reset(), None);
    run(&mut mcu, 4);
    assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Watchdog));
    assert_eq!(read(&mut mcu, RESET), ALL_HELD);
    assert_eq!(read(&mut mcu, REASON), 1);
    assert_eq!(read(&mut mcu, SCRATCH0), 0x1234_5678);
    assert_eq!(read(&mut mcu, TICKS_WATCHDOG_CTRL), 0);
    // "Both bits are zero for the case of a hardware reset."
    mcu.reset(Reset::External).unwrap();
    assert_eq!([REASON, SCRATCH0, PSM_WDSEL].map(|register| read(&mut mcu, register)), [0; 3]);
}

/// Table 1359: TRIGGER is "Trigger a watchdog reset". Table 1361: FORCE is bit
/// 1 of REASON. The core starts in the boot ROM again, and the SRAM keeps what
/// it holds.
#[test]
fn a_program_that_triggers_the_watchdog_starts_again() {
    let mut mcu = with(asm!(
        "
        lui a0, 0x400d8
        lw a1, 0xc(a0)
        addi a1, a1, 1
        sw a1, 0xc(a0)
        lw a2, 8(a0)
        li a3, 3
        beq a1, a3, 1f
        lui a4, 0x40018
        li a5, 0x1ffffff
        sw a5, 8(a4)
        lui a5, 0x80000
        sw a5, 0(a0)
    1:  j 1b
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    // Its third start, after a reset by TRIGGER.
    assert_eq!((x(&mcu, 11), x(&mcu, 12)), (3, 2));
}

/// Section 7.3.3: "The chip can be reset by taking the RUN pin low". Table
/// 1677: RUN has a pull-up, so a chip whose RUN is open runs.
#[test]
fn a_low_run_pin_holds_the_chip_in_reset() {
    let mut mcu = with(asm!("lui a1, 0x20001\n1: addi a0, a0, 1\nsw a0, 0(a1)\nj 1b"));
    let count = 0x2000_1000;
    let host = host_add(&mut mcu, "RUN");
    run(&mut mcu, 10);
    assert_eq!(mcu.sim.nets().level(mcu.pad("RUN").unwrap()), Level::High);
    let before = read(&mut mcu, count);
    assert!(before > 10);
    mcu.drive(host, Drive::Low);
    run(&mut mcu, 10);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::External));
    let held = read(&mut mcu, count);
    run(&mut mcu, 10);
    assert_eq!(read(&mut mcu, count), held);
    mcu.drive(host, Drive::HighZ);
    run(&mut mcu, 5);
    assert!(!mcu.chip.held_in_reset());
    assert!(read(&mut mcu, count) < before);
}

/// Section 7.4.1: "Following a watchdog reset trigger, the PSM restarts from a
/// point selected by the PSM WDSEL register." The ring oscillator comes after
/// the OTP, so what the Pico SDK selects, all but the two oscillators, resets
/// it too.
#[test]
fn a_block_before_the_first_one_selected_runs_on() {
    let sdk = ALL & !(1 << 2 | 1 << 3);
    for (wdsel, runs_on) in [(RESETS_STAGE, true), (ROSC_STAGE, false), (sdk, false)] {
        let mut mcu = ticking();
        let reset = read(&mut mcu, ROSC_DIV);
        mcu.write(ROSC_DIV, Word, 0xAA00 + 16).unwrap();
        trigger(&mut mcu, wdsel);
        let div = if runs_on { 0xAA00 + 16 } else { reset };
        assert_eq!(read(&mut mcu, ROSC_DIV), div, "{wdsel:#x}");
        assert_eq!(read(&mut mcu, REASON), 2);
    }
}

/// Table 1476: BOOTDIS is there as "Secure code running at a later stage can
/// unlock the pages by performing a watchdog reset that resets the OTP". Such a
/// reset moves NEXT to NOW, and gives the pages their locks after reset.
#[test]
fn a_reset_of_the_otp_unlocks_its_pages_and_disables_the_boot_vectors() {
    for (wdsel, lock, bootdis) in [(OTP_STAGE, 0, 1), (ROSC_STAGE, 3, 2)] {
        let mut mcu = ticking();
        mcu.write(SW_LOCK3, Word, 3).unwrap();
        mcu.write(OTP_BOOTDIS, Word, 2).unwrap();
        trigger(&mut mcu, wdsel);
        assert_eq!(read(&mut mcu, SW_LOCK3), lock, "{wdsel:#x}");
        assert_eq!(read(&mut mcu, OTP_BOOTDIS), bootdis, "{wdsel:#x}");
    }
}

/// Tables 564 and 568: bits 24 to 0 of the power-on state machine's WDSEL, and
/// bits 28 to 0 of that of RESETS. The first outlasts the reset that it
/// selects.
#[test]
fn the_selections_hold_a_bit_for_each_block() {
    let mut mcu = ticking();
    for (register, bits) in [(PSM_WDSEL, ALL), (RESETS_WDSEL, ALL_HELD)] {
        assert_eq!(read(&mut mcu, register), 0);
        mcu.write(register, Word, !0).unwrap();
        assert_eq!(read(&mut mcu, register), bits);
    }
    trigger(&mut mcu, ALL);
    assert_eq!([PSM_WDSEL, RESETS_WDSEL].map(|register| read(&mut mcu, register)), [ALL, 0]);
}

/// Table 564: WDSEL resets to 0, with which the power-on state machine resets
/// nothing. RESETS comes before CLOCKS there, and a reset without either has no
/// model.
#[test]
fn a_reset_that_leaves_the_clocks_or_resets_alone_is_not_modelled() {
    let what = "a watchdog reset for which WDSEL of the PSM leaves the clock generators or \
                RESETS alone";
    for wdsel in [0, CLOCKS_STAGE, PROC0_STAGE] {
        let mut mcu = ticking();
        mcu.write(PSM_WDSEL, Word, wdsel).unwrap();
        assert_eq!(unmodelled(mcu.write(CTRL, Word, TRIGGER)), ("WATCHDOG".into(), what));
    }
}

/// Section 7.4.1: "In the initial configuration, clk_ref runs from the ring
/// oscillator with no divider", and "Following a watchdog reset trigger, the
/// PSM restarts".
#[test]
fn a_watchdog_reset_clears_the_divisors_of_clk_ref_and_clk_sys() {
    let mut mcu = ticking();
    for divider in [CLK_REF_DIV, CLK_SYS_DIV] {
        mcu.write(divider, Word, 2 << 16).unwrap();
    }
    trigger(&mut mcu, ALL);
    assert_eq!([CLK_REF_DIV, CLK_SYS_DIV].map(|divider| read(&mut mcu, divider)), [1 << 16; 2]);
}
