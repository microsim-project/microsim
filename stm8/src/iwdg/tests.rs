//! The IWDG of an STM8S103F3, at the 2 MHz of reset, set up through the
//! debugger while the core loops, and watched at NRST.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, PeripheralFault};
use microsim_loader::parse_ihex;

use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_u1, named, of_u1};
use crate::rst::IWDGF;
use crate::stm8s103;

/// The LSI's start-up time, the only one the datasheets give: DS6120 rev 15
/// table 35.
const LSI_START_UP: Time = Time::from_us(7);

const KR: u32 = 0x50E0;
const PR: u32 = 0x50E1;
const RLR: u32 = 0x50E2;
const RST_SR: u32 = 0x50B3;
const CLK_CKDIVR: u32 = 0x50C6;

/// The most cycles a test program runs before it loops.
const MAX_CYCLES: u64 = 10_000;

/// Counts its runs in RAM at 0x0001, which the test clears first, so that a
/// reset shows.
const COUNTS: &str = stm8_asm!("ld a, 0x0001\n inc a\n ld 0x0001, a\n loop: jra loop");

/// OPT3 and NOPT3. DS6120 rev 15 table 11.
const OPT3: u32 = 0x4805;
const NOPT3: u32 = 0x4806;

/// A chip from `config`, starting at once, whose program has run once and
/// loops.
fn chip_with(config: Config) -> Standalone {
    chip_with_options(config, &[])
}

/// A chip from `config` with the option bytes `options`, each with its
/// address, as a programmer writes them, as [`chip_with`].
fn chip_with_options(config: Config, options: &[(u32, u8)]) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&parse_ihex(COUNTS).unwrap()).unwrap();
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

/// An STM8S103F3 with a typical LSI, as [`chip_with`].
fn chip() -> Standalone {
    chip_with(Config::new(stm8s103::device()))
}

fn runs(mcu: &Standalone) -> Option<u8> {
    mcu.mem.peek(0x0001)
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Byte, value).unwrap();
}

/// Write `key` to IWDG_KR now. Gives the time of the write.
fn key(mcu: &mut Standalone, key: u32) -> Time {
    write(mcu, KR, key);
    mcu.time_of_cycle(mcu.cycles())
}

/// Run until `time`.
fn run_to(mcu: &mut Standalone, time: Time) {
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// When NRST first fell after `from`: when the chip was reset.
fn reset_at(mcu: &Standalone, from: Time) -> Option<Time> {
    let history = mcu.nets().history(mcu.pin("NRST").unwrap());
    history.iter().find(|&&(time, level)| time > from && level == Level::Low).map(|&(t, _)| t)
}

/// One period of an LSI of `hz`, to the picosecond.
fn period(hz: u64) -> Time {
    Time::from_ps(1_000_000_000_000 / hz)
}

/// RM0016 rev 14 section 14.2: the reset comes "D = T + 6 x TLSI" after the
/// last refresh, where "T = 2 x TLSI x P x R", P the prescaler's division
/// and R the reload value plus 1. Check that the chip was reset no sooner
/// than that after `from`, and no later than one LSI period on, as the LSI
/// runs apart from the write, and the LSI's start-up time on if it starts
/// then.
fn assert_reset_after(mcu: &Standalone, from: Time, hz: u64, p: u64, r: u64, starts: bool) {
    let lsi = period(hz);
    let d = Time::from_ps(lsi.as_ps() * (2 * p * r + 6));
    let late = if starts { LSI_START_UP } else { Time::ZERO } + lsi + Time::from_ns(500);
    let reset = reset_at(mcu, from).expect("the chip was reset");
    assert!(reset >= from + d, "reset {} after {}, before D = {d}", reset - from, from);
    assert!(reset <= from + d + late, "reset {} after {}, D = {d}", reset - from, from);
}

/// RM0016 rev 14 section 14.2: 0xCC in IWDG_KR starts the watchdog, whose
/// counter "starts counting down from the reset value of 0xFF", with the
/// prescaler's reset value /4 (section 14.3.2). The LSI starts with it, and
/// D is 16.05 ms. The reset sets IWDGF (section 8.4.1), and stops the
/// watchdog: the chip starts again, and runs on.
#[test]
fn the_iwdg_resets_the_chip_unless_refreshed() {
    let mut mcu = chip();
    let started = key(&mut mcu, 0xCC);
    run_to(&mut mcu, started + Time::from_ms(16));
    assert_eq!((runs(&mcu), reset_at(&mcu, started)), (Some(1), None));
    run_to(&mut mcu, started + Time::from_ms(17));
    assert_reset_after(&mcu, started, 128_000, 4, 256, true);
    assert_eq!(runs(&mcu), Some(2));
    assert_eq!(mcu.read(RST_SR, Size::Byte), Ok(IWDGF.into()));
    run_to(&mut mcu, started + Time::from_ms(50));
    assert_eq!(runs(&mcu), Some(2), "the reset stopped the watchdog");
}

/// RM0016 rev 14 section 14.2: with the LSI ready 7 µs after the watchdog
/// starts it, and D counted from its first edge, the reset comes at the
/// first edge of fMASTER, at 2 MHz, at or after the LSI edge that ends D.
/// That is 2054 periods of 128 kHz, 16.046875 ms.
#[test]
fn the_reset_comes_at_the_first_edge_of_fmaster_after_the_lsis() {
    let mut mcu = chip();
    let started = key(&mut mcu, 0xCC);
    run_to(&mut mcu, started + Time::from_ms(17));
    let ends = Time::from_us(7) + Time::from_ns(16_046_875);
    assert_eq!(ends, Time::from_ns(16_053_875), "between two edges of fMASTER");
    assert_eq!(reset_at(&mcu, started), Some(started + Time::from_us(16_054)));
}

/// DS6120 rev 15 table 12: IWDG_HW in OPT3 has the IWDG "activated by
/// hardware", and RM0016 rev 14 section 14.2: it "is automatically enabled
/// at power-on, and generates a reset unless the key register is written by
/// the software before the counter reaches end of count". With IWDG_PR and
/// IWDG_RLR as after reset, D is 16.05 ms from when the chip runs, and the
/// watchdog starts again as the chip leaves the reset it caused.
#[test]
fn iwdg_hw_starts_the_watchdog_as_the_chip_leaves_reset() {
    let config = Config::new(stm8s103::device());
    let mut mcu = chip_with_options(config, &[(OPT3, 0x04), (NOPT3, 0xFB)]);
    run_to(&mut mcu, Time::from_ms(17));
    assert_reset_after(&mcu, Time::ZERO, 128_000, 4, 256, true);
    assert_eq!((runs(&mcu), mcu.read(RST_SR, Size::Byte)), (Some(2), Ok(IWDGF.into())));
    let reset = reset_at(&mcu, Time::ZERO).unwrap();
    let history = mcu.nets().history(mcu.pin("NRST").unwrap());
    let rose = history.iter().find(|&&(time, level)| time > reset && level == Level::High);
    let released = rose.expect("the chip left reset").0;
    run_to(&mut mcu, released + Time::from_ms(17));
    assert_reset_after(&mcu, released, 128_000, 4, 256, true);
    assert_eq!(runs(&mcu), Some(3));
}

/// RM0016 rev 14 section 14.2: 0xAA reloads the counter with IWDG_RLR, and
/// the reset follows D after it. IWDG_RLR = 0 gives table 28's shortest
/// timeout, 62.5 µs, and D is 6 LSI periods more.
#[test]
fn a_refresh_reloads_the_counter() {
    let mut mcu = chip();
    let started = key(&mut mcu, 0xCC);
    key(&mut mcu, 0x55);
    write(&mut mcu, RLR, 0x00);
    run_to(&mut mcu, started + Time::from_ms(5));
    let refreshed = key(&mut mcu, 0xAA);
    run_to(&mut mcu, refreshed + Time::from_us(200));
    assert_reset_after(&mcu, refreshed, 128_000, 4, 1, false);
}

/// RM0016 rev 14 section 14.2: refreshing before the timeout prevents the
/// reset.
#[test]
fn refreshing_in_time_keeps_the_chip_running() {
    let mut mcu = chip();
    let started = key(&mut mcu, 0xCC);
    key(&mut mcu, 0x55);
    write(&mut mcu, RLR, 0x00);
    let mut refreshed = key(&mut mcu, 0xAA);
    for _ in 0..20 {
        run_to(&mut mcu, refreshed + Time::from_us(80));
        refreshed = key(&mut mcu, 0xAA);
    }
    assert_eq!((runs(&mcu), reset_at(&mcu, started)), (Some(1), None));
    run_to(&mut mcu, refreshed + Time::from_us(200));
    assert_eq!(runs(&mcu), Some(2));
}

/// RM0016 rev 14 section 14.3.2: IWDG_PR divides the LSI by 4 to 256, and
/// table 28 gives the timeouts with a reload value of 0: 62.5 µs to 4 ms.
#[test]
fn the_prescaler_divides_the_counter_clock() {
    for pr in 0..=6 {
        let mut mcu = chip();
        key(&mut mcu, 0xCC);
        key(&mut mcu, 0x55);
        write(&mut mcu, PR, pr);
        write(&mut mcu, RLR, 0x00);
        let refreshed = key(&mut mcu, 0xAA);
        run_to(&mut mcu, refreshed + Time::from_ms(5));
        assert_reset_after(&mcu, refreshed, 128_000, 4 << pr, 1, false);
    }
}

/// The timeout follows the LSI, whose frequency differs from chip to chip:
/// T and D are in LSI periods. RM0016 rev 14 section 14.2.
#[test]
fn the_timeout_follows_the_lsi() {
    let config = Config::new(stm8s103::device()).param("fLSI", "110 kHz").unwrap();
    let mut mcu = chip_with(config);
    key(&mut mcu, 0xCC);
    key(&mut mcu, 0x55);
    write(&mut mcu, RLR, 0x00);
    let refreshed = key(&mut mcu, 0xAA);
    run_to(&mut mcu, refreshed + Time::from_us(300));
    assert_reset_after(&mcu, refreshed, 110_000, 4, 1, false);
}

/// RM0016 rev 14 section 14.1: the IWDG "is clocked by the 128 kHz LSI
/// internal RC clock source, and thus stays active even if the main clock
/// fails", so a change of fMASTER leaves its timeout as it was.
#[test]
fn a_change_of_the_master_clock_leaves_the_timeout() {
    let mut mcu = chip();
    key(&mut mcu, 0xCC);
    key(&mut mcu, 0x55);
    write(&mut mcu, PR, 6);
    write(&mut mcu, RLR, 0x00);
    let refreshed = key(&mut mcu, 0xAA);
    run_to(&mut mcu, refreshed + Time::from_ms(1));
    write(&mut mcu, CLK_CKDIVR, 0x00);
    assert_eq!(mcu.chip.clock().hz(), 16_000_000);
    run_to(&mut mcu, refreshed + Time::from_ms(5));
    assert_eq!(mcu.chip.clock().hz(), 2_000_000, "the reset put HSIDIV back");
    assert_reset_after(&mcu, refreshed, 128_000, 256, 1, false);
}

/// RM0016 rev 14 section 14.2: "The IWDG_PR and IWDG_RLR registers are
/// write protected. To modify them, first write the KEY_ACCESS code (0x55)",
/// and "The sequence can be aborted by writing 0xAA".
#[test]
fn iwdg_pr_and_iwdg_rlr_take_writes_only_after_0x55() {
    let mut mcu = chip();
    key(&mut mcu, 0xCC);
    write(&mut mcu, PR, 3);
    write(&mut mcu, RLR, 0x12);
    let read = |mcu: &mut Standalone| (mcu.read(PR, Size::Byte), mcu.read(RLR, Size::Byte));
    assert_eq!(read(&mut mcu), (Ok(0), Ok(0xFF)), "as after reset");
    key(&mut mcu, 0x55);
    write(&mut mcu, PR, 3);
    write(&mut mcu, RLR, 0x12);
    assert_eq!(read(&mut mcu), (Ok(3), Ok(0x12)));
    key(&mut mcu, 0xAA);
    write(&mut mcu, PR, 4);
    write(&mut mcu, RLR, 0x34);
    assert_eq!(read(&mut mcu), (Ok(3), Ok(0x12)));
}

/// RM0016 rev 14 section 14.3: IWDG_KR is write-only, IWDG_PR 0b111 and
/// bits 7:3 are reserved, and the watchdog "can be configured" "once
/// enabled".
#[test]
fn what_is_not_modelled_or_undefined_faults() {
    let mut mcu = chip();
    assert!(
        matches!(mcu.read(KR, Size::Byte).map_err(of_u1), Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "IWDG")
    );
    key(&mut mcu, 0x55);
    let before = "configuring the IWDG before starting it with 0xCC in IWDG_KR";
    assert_eq!(
        mcu.write(RLR, Size::Byte, 0x12),
        Err(in_u1(named("IWDG", PeripheralFault::Unmodelled { what: before })))
    );
    key(&mut mcu, 0xCC);
    for value in [0b111, 0b1000] {
        let reserved = "a reserved IWDG_PR value or bit (section 14.3.2)";
        assert_eq!(
            mcu.write(PR, Size::Byte, value),
            Err(in_u1(named("IWDG", PeripheralFault::Unmodelled { what: reserved })))
        );
    }
    assert_eq!(
        mcu.read(PR, Size::Half),
        Err(in_u1(named(
            "IWDG",
            PeripheralFault::Unmodelled { what: "an access to the IWDG wider than a byte" }
        )))
    );
}

/// Unless set, fLSI is anywhere within the datasheet's limits, as the
/// simulation's seed chooses. DS6120 rev 15 table 35.
#[test]
fn the_lsi_is_as_the_simulation_chooses() {
    let device = stm8s103::device();
    let mut mcu = Standalone::new(Config::new(device).skip_start_up()).unwrap();
    mcu.load(&parse_ihex(stm8_asm!("loop: jra loop")).unwrap()).unwrap();
    let draw = microsim_core::param::draw(mcu.sim.seed(), "U1", "fLSI");
    let hz = device.lsi_frequency.nearest(Param::Random, draw).unwrap().as_hz();
    assert_ne!(hz, 128_000);
    let started = key(&mut mcu, 0xCC);
    run_to(&mut mcu, started + Time::from_ms(25));
    assert_reset_after(&mcu, started, hz, 4, 256, true);
}
