//! The WWDG of an STM8S103F3, at the 2 MHz of reset unless a test sets
//! 16 MHz, set up through the debugger while the core loops, and watched at
//! NRST.

use microsim_asm::stm8_asm;
use microsim_core::PeripheralFault;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_loader::ihex_parse;

use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_u1, named};
use crate::rst::WWDGF;
use crate::stm8s103;

const CR: u32 = 0x50D1;
const WR: u32 = 0x50D2;
const RST_SR: u32 = 0x50B3;
const CLK_CKDIVR: u32 = 0x50C6;

/// The most cycles a test program runs before it loops.
const MAX_CYCLES: u64 = 10_000;

/// Counts its runs in RAM at 0x0001, which the test clears first, so that a
/// reset shows.
const COUNTS: &str = stm8_asm!("ld a, 0x0001\n inc a\n ld 0x0001, a\n loop: jra loop");

/// A step of the counter at 2 MHz: 12288 cycles. RM0016 rev 14 section
/// 15.9.1.
const STEP: Time = Time::from_us(6144);

/// OPT3 and NOPT3, with WWDG_HW set. DS6120 rev 15 tables 11 and 12.
const WWDG_HW: [(u32, u8); 2] = [(0x4805, 0x02), (0x4806, 0xFD)];

/// An STM8S103F3, starting at once, whose program has run once and loops.
fn chip() -> Standalone {
    chip_with_options(&[])
}

/// An STM8S103F3 with the option bytes `options`, each with its address,
/// as a programmer writes them, as [`chip`].
fn chip_with_options(options: &[(u32, u8)]) -> Standalone {
    let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(COUNTS).unwrap()).unwrap();
    for &(addr, value) in options {
        mcu.write(addr, Size::Byte, value.into()).unwrap();
    }
    mcu.write(0x0001, Size::Byte, 0).unwrap();
    // The run ends at the loop, or after MAX_CYCLES while a watchdog runs.
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Halted | Stop::Deadline)), "{stop:?}");
    assert_eq!(runs(&mcu), Some(1));
    mcu
}

fn runs(mcu: &Standalone) -> Option<u8> {
    mcu.mem.peek(0x0001)
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Byte).unwrap()
}

/// Write `value` at `addr` now. Gives the time of the write.
fn write(mcu: &mut Standalone, addr: u32, value: u32) -> Time {
    mcu.write(addr, Size::Byte, value).unwrap();
    mcu.time_of_cycle(mcu.cycles())
}

/// Run until `time`.
fn run_to(mcu: &mut Standalone, time: Time) {
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// When NRST first fell after `from`: when the chip was reset.
fn reset_at(mcu: &Standalone, from: Time) -> Option<Time> {
    let history = mcu.nets().history(mcu.pad("NRST").unwrap());
    history.iter().find(|&&(time, level)| time > from && level == Level::Low).map(|&(t, _)| t)
}

/// RM0016 rev 14 section 15.3: the timeout "varies between a minimum and a
/// maximum value due to the unknown status of the prescaler when writing
/// to the WWDG_CR register". Check that the chip was reset `steps` steps of
/// `step` after `from` at most, and one step less at least, and that the
/// reset set WWDGF (section 8.4.1).
fn assert_reset_after(mcu: &mut Standalone, from: Time, steps: u64, step: Time) {
    let reset = reset_at(mcu, from).expect("the chip was reset");
    let most = Time::from_ps(step.as_ps() * steps);
    let least = Time::from_ps(step.as_ps() * (steps - 1));
    assert!(reset > from + least, "reset {} after {from}, before {least}", reset - from);
    assert!(reset <= from + most, "reset {} after {from}, after {most}", reset - from);
    assert_eq!(read(mcu, RST_SR), u32::from(WWDGF));
}

/// RM0016 rev 14 section 15.3: the counter "is free-running: It counts down
/// even if the watchdog is disabled", one step "every 12288 fCPU cycles"
/// (section 15.9.1), from WWDG_CR's reset value 0x7F (table 32). The
/// prescaler counts from the end of the reset.
#[test]
fn the_counter_counts_down_while_the_watchdog_is_stopped() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, CR), 0x7F);
    run_to(&mut mcu, STEP - Time::from_us(1));
    assert_eq!(read(&mut mcu, CR), 0x7F);
    run_to(&mut mcu, STEP + Time::from_us(1));
    assert_eq!(read(&mut mcu, CR), 0x7E);
    run_to(&mut mcu, Time::from_ps(STEP.as_ps() * 10) + Time::from_us(1));
    assert_eq!(read(&mut mcu, CR), 0x75);
    assert_eq!(reset_at(&mcu, Time::ZERO), None);
}

/// A 7-bit downcounter wraps from 0x00 to 0x7F. RM0016 rev 14 section 15.3
/// does not say so: see the TODO in [`crate::wwdg`].
#[test]
fn the_stopped_counter_wraps_through_its_7_bits() {
    let mut mcu = chip();
    write(&mut mcu, CR, 0x00);
    run_to(&mut mcu, STEP + Time::from_us(1));
    assert_eq!(read(&mut mcu, CR), 0x7F);
}

/// RM0016 rev 14 section 15.3: with WDGA set, the chip is reset when the
/// counter "rolls over from 0x40 to 0x3F". Section 15.4: "tWWDG = TCPU x
/// 12288 x (T[5:0] + 1)", which table 30 gives as 393.216 ms for T[6:0] =
/// 7Fh at 2 MHz. A reset stops the watchdog (section 15.9.1), and the chip
/// runs on.
#[test]
fn the_watchdog_resets_the_chip_when_t6_clears() {
    let mut mcu = chip();
    run_to(&mut mcu, Time::from_ms(1));
    let started = write(&mut mcu, CR, 0xFF);
    assert_eq!(read(&mut mcu, CR), 0xFF);
    run_to(&mut mcu, started + Time::from_ms(380));
    assert_eq!((runs(&mcu), reset_at(&mcu, started)), (Some(1), None));
    run_to(&mut mcu, started + Time::from_ms(400));
    assert_reset_after(&mut mcu, started, 64, STEP);
    assert_eq!(runs(&mcu), Some(2));
    assert_eq!(read(&mut mcu, CR) & 0x80, 0, "the reset stopped the watchdog");
    run_to(&mut mcu, started + Time::from_ms(1200));
    assert_eq!(runs(&mcu), Some(2));
}

/// RM0016 rev 14 table 30: T[6:0] = 40h gives 6.144 ms at 2 MHz, a single
/// step.
#[test]
fn the_shortest_timeout_is_one_step() {
    let mut mcu = chip();
    run_to(&mut mcu, Time::from_ms(3));
    let started = write(&mut mcu, CR, 0xC0);
    run_to(&mut mcu, started + Time::from_ms(7));
    assert_reset_after(&mut mcu, started, 1, STEP);
}

/// RM0016 rev 14 table 30: at 16 MHz, T[6:0] = 7Fh gives 49.152 ms, and
/// 40h gives 0.768 ms. The prescaler counts cycles of fCPU, which CLK_CKDIVR
/// = 0 makes 16 MHz (section 9.9.6).
#[test]
fn the_timeout_follows_fcpu() {
    let step = Time::from_us(768);
    for (t, steps) in [(0xFF, 64), (0xC0, 1)] {
        let mut mcu = chip();
        write(&mut mcu, CLK_CKDIVR, 0x00);
        run_to(&mut mcu, Time::from_ms(1));
        let started = write(&mut mcu, CR, t);
        run_to(&mut mcu, started + Time::from_ms(50));
        assert_reset_after(&mut mcu, started, steps, step);
    }
}

/// RM0016 rev 14 sections 9.4 and 15.9.1: fCPU clocks the WWDG, and the
/// counter steps every 12288 of its cycles. CPUDIV = 1 halves fCPU (section
/// 9.9.6), so the step after the write takes twice as long, less what the
/// prescaler counted before it.
#[test]
fn the_counter_counts_fcpu_which_cpudiv_divides() {
    let mut mcu = chip();
    let written = write(&mut mcu, CLK_CKDIVR, 0x19);
    let step = Time::from_ps(STEP.as_ps() * 2) - written;
    run_to(&mut mcu, step - Time::from_us(2));
    assert_eq!(read(&mut mcu, CR), 0x7F);
    run_to(&mut mcu, step + Time::from_us(2));
    assert_eq!(read(&mut mcu, CR), 0x7E);
}

/// RM0016 rev 14 section 15.4: "tWWDG = TCPU x 12288 x (T[5:0] + 1)": with
/// CPUDIV = 7, fCPU is fMASTER/128 (section 9.9.6), 15.625 kHz at 2 MHz,
/// and a step 786.432 ms.
#[test]
fn the_timeout_follows_cpudiv() {
    let mut mcu = chip();
    write(&mut mcu, CLK_CKDIVR, 0x1F);
    run_to(&mut mcu, Time::from_ms(1));
    let started = write(&mut mcu, CR, 0xC0);
    run_to(&mut mcu, started + Time::from_ms(800));
    assert_reset_after(&mut mcu, started, 1, Time::from_ps(STEP.as_ps() * 128));
}

/// The model works out when the watchdog runs out as it starts or is
/// written, so a change of fCPU after that faults.
#[test]
fn changing_cpudiv_while_the_watchdog_runs_faults() {
    let mut mcu = chip();
    write(&mut mcu, CR, 0xFF);
    assert_eq!(
        mcu.write(CLK_CKDIVR, Size::Byte, 0x19),
        Err(in_u1(named(
            "CLK",
            PeripheralFault::Unmodelled {
                what: "changing CLK_CKDIVR.CPUDIV while the WWDG runs on fCPU"
            }
        )))
    );
    write(&mut mcu, CLK_CKDIVR, 0x18);
}

/// RM0016 rev 14 section 8.3.3: "The application software can trigger
/// reset by clearing bit T6 in the WWDG_CR register", which section 15.3
/// calls "an immediate reset". It sets WWDGF.
#[test]
fn clearing_t6_resets_the_chip_at_once() {
    let mut mcu = chip();
    let written = write(&mut mcu, CR, 0x80 | 0x3F);
    run_to(&mut mcu, written + Time::from_us(100));
    let reset = reset_at(&mcu, written - Time::from_us(1)).expect("the chip was reset");
    assert!(reset <= written + Time::from_us(1), "reset {} after the write", reset - written);
    assert_eq!(read(&mut mcu, RST_SR), u32::from(WWDGF));
    assert_eq!(runs(&mcu), Some(2));
}

/// The same by the program's own write, whose instruction the reset ends. It
/// clears T6 on its first run only.
#[test]
fn a_program_resets_the_chip_by_clearing_t6() {
    let mut mcu = running(
        stm8_asm!(
            "ld a, 0x0001\n inc a\n ld 0x0001, a\n cp a, #1\n jrne loop\n\
             mov 0x50D1, #0x80\n mov 0x0001, #0x55\n loop: jra loop"
        ),
        &[],
    );
    run_to(&mut mcu, Time::from_ms(1));
    let reset = reset_at(&mcu, Time::ZERO).expect("the chip was reset");
    assert!(reset < Time::from_us(20), "reset at {reset}");
    assert_eq!(runs(&mcu), Some(2));
    assert_eq!(read(&mut mcu, RST_SR), u32::from(WWDGF));
}

/// RM0016 rev 14 section 15.3: "If the software refreshes the counter while
/// the counter is greater than the value stored in the window register,
/// then a reset is generated."
#[test]
fn a_refresh_above_the_window_resets_the_chip() {
    let mut mcu = chip();
    write(&mut mcu, CR, 0xFF);
    write(&mut mcu, WR, 0x70);
    run_to(&mut mcu, Time::from_ms(40));
    assert_eq!(read(&mut mcu, CR), 0xF9);
    let refreshed = write(&mut mcu, CR, 0xFF);
    run_to(&mut mcu, refreshed + Time::from_us(100));
    let reset = reset_at(&mcu, refreshed - Time::from_us(1)).expect("the chip was reset");
    assert!(reset <= refreshed + Time::from_us(1), "reset {} after the write", reset - refreshed);
    assert_eq!(read(&mut mcu, RST_SR), u32::from(WWDGF));
}

/// RM0016 rev 14 section 15.3: "the downcounter must be reloaded when its
/// value is lower than the window register value and greater than 0x3F".
/// Refreshed so, the watchdog keeps the chip running, and resets it once
/// the refreshes stop.
#[test]
fn a_refresh_in_the_window_reloads_the_counter() {
    let mut mcu = chip();
    let mut refreshed = write(&mut mcu, CR, 0xC8);
    write(&mut mcu, WR, 0x45);
    for _ in 0..10 {
        run_to(&mut mcu, refreshed + Time::from_ms(40));
        assert!(matches!(read(&mut mcu, CR), 0xC1 | 0xC2));
        refreshed = write(&mut mcu, CR, 0xC8);
    }
    assert_eq!((runs(&mcu), reset_at(&mcu, Time::ZERO)), (Some(1), None));
    run_to(&mut mcu, refreshed + Time::from_ms(60));
    assert_reset_after(&mut mcu, refreshed, 9, STEP);
}

/// RM0016 rev 14 section 15.9.1: WDGA "is set by software and only cleared
/// by hardware after a reset". Writing 0 to it loads the counter, and the
/// watchdog runs on.
#[test]
fn firmware_cannot_stop_the_watchdog() {
    let mut mcu = chip();
    write(&mut mcu, CR, 0xFF);
    let written = write(&mut mcu, CR, 0x41);
    assert_eq!(read(&mut mcu, CR), 0xC1);
    run_to(&mut mcu, written + Time::from_ms(13));
    assert_reset_after(&mut mcu, written, 2, STEP);
}

/// The model does not know whether a write that starts the watchdog while
/// the counter is above the window resets the chip: RM0016 rev 14 section
/// 15.3 does not say whether the comparison waits for WDGA.
#[test]
fn starting_the_watchdog_above_the_window_faults() {
    let mut mcu = chip();
    write(&mut mcu, WR, 0x60);
    assert_eq!(
        mcu.write(CR, Size::Byte, 0xFF),
        Err(in_u1(named(
            "WWDG",
            PeripheralFault::Unmodelled {
                what: "starting the WWDG while its counter is above WWDG_WR"
            }
        )))
    );
}

/// RM0016 rev 14 section 15.9.2: bit 7 of WWDG_WR is reserved.
#[test]
fn the_reserved_bit_of_wwdg_wr_faults() {
    let mut mcu = chip();
    assert_eq!(
        mcu.write(WR, Size::Byte, 0xFF),
        Err(in_u1(named(
            "WWDG",
            PeripheralFault::Unmodelled {
                what: "WWDG_WR's reserved bit 7 (RM0016 rev 14 section 15.9.2)"
            }
        )))
    );
    write(&mut mcu, WR, 0x55);
    assert_eq!(read(&mut mcu, WR), 0x55);
}

#[test]
fn an_access_wider_than_a_byte_faults() {
    let mut mcu = chip();
    assert_eq!(
        mcu.read(CR, Size::Half),
        Err(in_u1(named(
            "WWDG",
            PeripheralFault::Unmodelled { what: "an access to the WWDG wider than a byte" }
        )))
    );
}

/// RM0016 rev 14 section 15.6: with WWDG_HW in OPT3, "the watchdog is always
/// active and the WDGA bit in the WWDG_CR register is not used". The
/// counter, from 0x7F as the chip leaves reset (table 32), resets the chip
/// as it rolls over from 0x40 to 0x3F, 64 steps on (section 15.9.1), with
/// WDGA clear, and again after that reset. DS6120 rev 15 table 12: "WWDG
/// window watchdog activated by hardware".
#[test]
fn wwdg_hw_runs_the_watchdog_from_reset() {
    let mut mcu = chip_with_options(&WWDG_HW);
    assert_eq!(read(&mut mcu, CR), 0x7F, "WDGA clear");
    let first = Time::from_ps(STEP.as_ps() * 64);
    run_to(&mut mcu, first + Time::from_ms(1));
    assert_reset_after(&mut mcu, Time::ZERO, 64, STEP);
    assert_eq!(runs(&mcu), Some(2));
    let reset = reset_at(&mcu, Time::ZERO).unwrap();
    let history = mcu.nets().history(mcu.pad("NRST").unwrap());
    let rose = history.iter().find(|&&(time, level)| time > reset && level == Level::High);
    let released = rose.expect("the chip left reset").0;
    run_to(&mut mcu, released + first + Time::from_ms(1));
    assert_reset_after(&mut mcu, released, 64, STEP);
    assert_eq!(runs(&mcu), Some(3));
}

/// RM0016 rev 14 section 15.6: with WWDG_HW the watchdog is always active,
/// so a write that clears T6 resets the chip at once, as the software reset
/// of section 15.3 does with WDGA set.
#[test]
fn with_wwdg_hw_clearing_t6_resets_the_chip_at_once() {
    let mut mcu = chip_with_options(&WWDG_HW);
    let written = write(&mut mcu, CR, 0x3F);
    run_to(&mut mcu, written + Time::from_us(100));
    let reset = reset_at(&mcu, written - Time::from_us(1)).expect("the chip was reset");
    assert!(reset <= written + Time::from_us(1), "reset {} after the write", reset - written);
    assert_eq!(read(&mut mcu, RST_SR), u32::from(WWDGF));
}

/// OPT3 and NOPT3, with WWDG_HALT set. DS6120 rev 15 tables 11 and 12.
const WWDG_HALT: [(u32, u8); 2] = [(0x4805, 0x01), (0x4806, 0xFE)];

/// An STM8S103F3 with the option bytes `options`, starting at once, running
/// `hex`.
fn running(hex: &str, options: &[(u32, u8)]) -> Standalone {
    let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    for &(addr, value) in options {
        mcu.write(addr, Size::Byte, value.into()).unwrap();
    }
    mcu.write(0x0001, Size::Byte, 0).unwrap();
    mcu
}

/// RM0016 rev 14 section 15.5 table 31: with WWDG_HALT set, "A reset is
/// generated instead of entering Halt mode", which DS6120 rev 15 table 12
/// has "if WWDG active". The program starts the watchdog and halts on its
/// first run only.
#[test]
fn with_wwdg_halt_halt_resets_the_chip_while_the_watchdog_runs() {
    let mut mcu = running(
        stm8_asm!(
            "ld a, 0x0001\n inc a\n ld 0x0001, a\n cp a, #1\n jrne loop\n\
             mov 0x50D1, #0xFF\n halt\n loop: jra loop"
        ),
        &WWDG_HALT,
    );
    run_to(&mut mcu, Time::from_ms(1));
    let reset = reset_at(&mcu, Time::ZERO).expect("the chip was reset");
    assert!(reset < Time::from_us(20), "reset at {reset}");
    assert_eq!(runs(&mcu), Some(2));
    assert_eq!(read(&mut mcu, RST_SR), u32::from(WWDGF));
}

/// With WWDG_HALT set, Halt mode with the watchdog stopped is Halt mode.
#[test]
fn with_wwdg_halt_halt_with_the_watchdog_stopped_halts() {
    let mut mcu = running(stm8_asm!("halt\n loop: jra loop"), &WWDG_HALT);
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(reset_at(&mcu, Time::ZERO), None);
}

/// RM0016 rev 14 section 15.5 table 31: Halt mode decrements the counter
/// once, which from 0x40 would clear T6 and reset the chip, but "No
/// watchdog reset is generated". What hardware does then, the model does
/// not cover.
#[test]
fn halt_mode_with_the_running_counter_at_0x40_faults() {
    let mut mcu = running(stm8_asm!("mov 0x50D1, #0xC0\n halt\n loop: jra loop"), &[]);
    let fault = named(
        "WWDG",
        PeripheralFault::Unmodelled {
            what: "Halt mode with the WWDG's counter at 0x40, which the decrement as it starts \
                   takes to 0x3F",
        },
    );
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Err(in_u1(fault)));
}
