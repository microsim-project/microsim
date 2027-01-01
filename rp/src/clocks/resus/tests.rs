//! Tests of the resus circuit on a whole chip, whose registers the test reads
//! and writes, as a debugger would. Quotes, sections and tables are of
//! RP2040-datasheet build 4c5ccacb2c2f.

use microsim_arm::mcu::Standalone;
use microsim_arm::scs::exception::IRQ0;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use crate::tests::chip_with_xosc;

const CLOCKS: u32 = 0x4000_8000;
const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
const CLK_SYS_CTRL: u32 = CLOCKS + 0x3C;
const CLK_SYS_DIV: u32 = CLOCKS + 0x40;
const CLK_SYS_SELECTED: u32 = CLOCKS + 0x44;
const RESUS_CTRL: u32 = CLOCKS + 0x78;
const RESUS_STATUS: u32 = CLOCKS + 0x7C;
const INTR: u32 = CLOCKS + 0xB8;
const INTE: u32 = CLOCKS + 0xBC;
const INTF: u32 = CLOCKS + 0xC0;
const INTS: u32 = CLOCKS + 0xC4;
const PLL_SYS: u32 = 0x4002_8000;
const PLL_PWR: u32 = PLL_SYS + 0x4;
/// RESET of the reset controller, with its alias for an atomic set.
const RESET_SET: u32 = 0x4000_E000;

const ENABLE: u32 = 1 << 8;
const FRCE: u32 = 1 << 12;
const CLEAR: u32 = 1 << 16;

/// PWR of a PLL that runs, and after reset.
const PLL_ON: u32 = 0x04;
const PLL_OFF: u32 = 0x2D;

/// "2 * clk_ref freq / clk_sys_min_freq", as the Pico SDK has it.
const TIMEOUT: u32 = 6;

/// CLOCKS_IRQ (table 80).
const IRQ: u32 = 17;

const MHZ: u64 = 1_000_000;

#[track_caller]
fn read(chip: &mut Standalone, address: u32) -> u32 {
    chip.read(address, Size::Word).unwrap()
}

#[track_caller]
fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

/// Assert that the write raises a fault with `text`.
#[track_caller]
fn assert_refused(chip: &mut Standalone, address: u32, value: u32, text: &str) {
    let fault = chip.write(address, Size::Word, value).unwrap_err().to_string();
    assert!(fault.contains(text), "{fault}");
}

fn wait(chip: &mut Standalone, time: Time) {
    let until = chip.now() + time;
    chip.advance_to(until).unwrap();
}

/// A chip whose clk_ref is the crystal's 12 MHz and whose clk_sys is the system
/// PLL's 125 MHz.
fn chip() -> Standalone {
    let mut chip = chip_with_xosc();
    write(&mut chip, CLK_REF_CTRL, 2);
    write(&mut chip, PLL_SYS + 0x8, 125);
    write(&mut chip, PLL_SYS + 0xC, 6 << 16 | 2 << 12);
    write(&mut chip, PLL_PWR, PLL_ON);
    crate::tests::pll_lock(&mut chip);
    write(&mut chip, CLK_SYS_CTRL, 1);
    chip
}

/// Tables 238, 239 and 254 to 257 have the registers after reset.
#[test]
fn the_circuit_is_off_after_reset() {
    let mut chip = crate::tests::chip();
    assert_eq!(read(&mut chip, RESUS_CTRL), 0xFF);
    for register in [RESUS_STATUS, INTR, INTE, INTF, INTS] {
        assert_eq!(read(&mut chip, register), 0);
    }
}

/// Section 2.15.5: stopping clk_sys "will normally cause an unrecoverable
/// lock-up of the cores".
#[test]
fn stopping_the_system_clock_without_the_circuit_stops_the_run() {
    assert_refused(&mut chip(), PLL_PWR, PLL_OFF, "a change of the PLL that clk_sys runs from");
}

/// Section 2.15.5: the circuit "forces clk_sys to be driven from clk_ref if no
/// clk_sys edges are detected". Table 238: TIMEOUT is "a number of clk_ref
/// cycles". Table 239: bit 0 of CLK_SYS_RESUS_STATUS is RESUSSED.
///
/// An RP2040 B1 looked at one interval after the other, of TIMEOUT and one
/// cycles, from ENABLE on. So the chip goes on two intervals after that, if the
/// clock stopped in the first. CLK_SYS_SELECTED was 1 then.
///
/// The PLL is powered down, loses its post dividers alone, or is held in reset.
#[test]
fn a_chip_whose_pll_stops_goes_on_from_clk_ref_after_the_timeout() {
    for (address, value) in [(PLL_PWR, PLL_OFF), (PLL_PWR, PLL_ON | 8), (RESET_SET, 1 << 12)] {
        for timeout in [TIMEOUT, 120] {
            let mut chip = chip();
            write(&mut chip, RESUS_CTRL, ENABLE | timeout);
            assert_eq!(read(&mut chip, RESUS_STATUS), 0);
            let (enabled, cycle) = (chip.now(), chip.cycles());
            write(&mut chip, address, value);
            let still = Time::from_ps(2 * u64::from(timeout + 1) * 1_000_000 / 12);
            chip.advance_to(enabled + still - Time::from_ns(40)).unwrap();
            assert!(chip.cycles() <= cycle + 2, "{address:#x} {timeout}");
            wait(&mut chip, Time::from_us(1));
            assert!(chip.cycles() > cycle + 9, "{address:#x} {timeout}");
            assert_eq!(chip.chip.clock().hz(), 12 * MHZ);
            assert_eq!(read(&mut chip, RESUS_STATUS), 1);
            // CLK_SYS_CTRL has the PLL still.
            assert_eq!(read(&mut chip, CLK_SYS_CTRL), 1);
            assert_eq!(read(&mut chip, CLK_SYS_SELECTED), 1);
        }
    }
}

/// As above: a clock that stops in a later interval is found at the end of the
/// one after that. On an RP2040 B1 with a TIMEOUT of 255 the stops in the first
/// 245 cycles of `clk_ref` were all found at once, and those at 269 and 293 256
/// cycles later.
#[test]
fn the_circuit_finds_a_stop_at_the_end_of_the_next_interval() {
    for (stop, found) in [(29, 512), (245, 512), (269, 768), (293, 768), (520, 1_024)] {
        let mut chip = chip();
        let cycles = |cycles: u64| Time::from_ps(cycles * 1_000_000 / 12);
        write(&mut chip, RESUS_CTRL, ENABLE | 255);
        let (enabled, cycle) = (chip.now(), chip.cycles());
        wait(&mut chip, cycles(stop));
        // Writing the same again begins no new interval.
        write(&mut chip, RESUS_CTRL, ENABLE | 255);
        write(&mut chip, PLL_PWR, PLL_OFF);
        let ran = chip.cycles();
        assert!(ran > cycle);
        chip.advance_to(enabled + cycles(found) - Time::from_ns(40)).unwrap();
        assert!(chip.cycles() <= ran + 2, "{stop}");
        wait(&mut chip, Time::from_us(1));
        assert!(chip.cycles() > ran + 9, "{stop}");
    }
}

/// Section 2.15.5, as above: clk_sys is switched to a PLL that is off.
#[test]
fn a_switch_to_a_pll_that_is_off_is_resuscitated() {
    let mut chip = chip_with_xosc();
    write(&mut chip, CLK_REF_CTRL, 2);
    write(&mut chip, RESUS_CTRL, ENABLE | TIMEOUT);
    write(&mut chip, CLK_SYS_CTRL, 1);
    wait(&mut chip, Time::from_us(2));
    assert_eq!(read(&mut chip, RESUS_STATUS), 1);
}

/// Section 2.15.5: "It is possible to continue running after a resus event by
/// reconfiguring clk_sys then clearing the resus by writing the CLEAR bit".
#[test]
fn clearing_the_resus_gives_the_system_clock_its_source_back() {
    let mut chip = chip();
    write(&mut chip, RESUS_CTRL, ENABLE | TIMEOUT);
    write(&mut chip, PLL_PWR, PLL_OFF);
    wait(&mut chip, Time::from_us(2));
    write(&mut chip, PLL_PWR, PLL_ON);
    crate::tests::pll_lock(&mut chip);
    wait(&mut chip, Time::from_us(2));
    assert_eq!(chip.chip.clock().hz(), 12 * MHZ);
    write(&mut chip, RESUS_CTRL, CLEAR | ENABLE | TIMEOUT);
    wait(&mut chip, Time::from_us(2));
    assert_eq!(chip.chip.clock().hz(), 125 * MHZ);
    assert_eq!(read(&mut chip, RESUS_STATUS), 0);
    // It looks for the edges again once CLEAR is 0.
    write(&mut chip, RESUS_CTRL, ENABLE | TIMEOUT);
    write(&mut chip, PLL_PWR, PLL_OFF);
    wait(&mut chip, Time::from_us(2));
    assert_eq!(read(&mut chip, RESUS_STATUS), 1);
}

/// A chip whose PLL is still off as CLEAR is set has no clock again.
#[test]
fn clearing_the_resus_with_the_pll_still_off_stops_the_run() {
    let mut chip = chip();
    write(&mut chip, RESUS_CTRL, ENABLE | TIMEOUT);
    write(&mut chip, PLL_PWR, PLL_OFF);
    wait(&mut chip, Time::from_us(2));
    let what = "a clock from a PLL that has no output";
    assert_refused(&mut chip, RESUS_CTRL, CLEAR | ENABLE | TIMEOUT, what);
}

/// Section 2.15.5: "There is no way for resus to revive the chip if clk_ref is
/// also stopped."
///
/// clk_sys runs from clk_ref, and that from the USB PLL.
#[test]
fn a_clk_ref_that_stops_too_stops_the_run() {
    let mut chip = chip_with_xosc();
    let pll = PLL_SYS + 0x4000;
    write(&mut chip, pll + 0x8, 100);
    write(&mut chip, pll + 0xC, 5 << 16 | 5 << 12);
    write(&mut chip, pll + 0x4, PLL_ON);
    crate::tests::pll_lock(&mut chip);
    write(&mut chip, CLK_REF_CTRL, 1);
    write(&mut chip, RESUS_CTRL, ENABLE | TIMEOUT);
    assert_refused(&mut chip, pll + 0x4, PLL_OFF, "a change of the PLL that clk_sys runs from");
}

/// Table 238: FRCE is to "Force a resus, for test purposes only".
#[test]
fn a_resus_can_be_forced() {
    let mut chip = chip();
    write(&mut chip, RESUS_CTRL, FRCE | ENABLE | TIMEOUT);
    wait(&mut chip, Time::from_us(1));
    assert_eq!(chip.chip.clock().hz(), 12 * MHZ);
    assert_eq!(read(&mut chip, RESUS_STATUS), 1);
    write(&mut chip, RESUS_CTRL, ENABLE | TIMEOUT);
    assert_eq!(read(&mut chip, RESUS_STATUS), 1);
    write(&mut chip, RESUS_CTRL, CLEAR | ENABLE | TIMEOUT);
    wait(&mut chip, Time::from_us(1));
    assert_eq!(chip.chip.clock().hz(), 125 * MHZ);
}

/// Tables 254 to 257: bit 0 of INTR, INTE, INTF and INTS is CLK_SYS_RESUS.
/// Table 80: CLOCKS_IRQ is interrupt 17.
#[test]
fn a_resus_requests_an_interrupt_if_it_is_enabled() {
    for enabled in [false, true] {
        let mut chip = chip();
        write(&mut chip, INTE, enabled.into());
        write(&mut chip, RESUS_CTRL, ENABLE | TIMEOUT);
        wait(&mut chip, Time::from_us(1));
        assert!(!chip.cpu.scs.is_pending(IRQ0 + IRQ));
        write(&mut chip, PLL_PWR, PLL_OFF);
        wait(&mut chip, Time::from_us(2));
        assert_eq!(read(&mut chip, INTR), 1);
        assert_eq!(read(&mut chip, INTS), enabled.into());
        assert_eq!(chip.cpu.scs.is_pending(IRQ0 + IRQ), enabled);
    }
}

/// Table 256: INTF is "Interrupt Force".
#[test]
fn the_interrupt_can_be_forced() {
    let mut chip = chip();
    write(&mut chip, INTF, 0xFFFF_FFFF);
    wait(&mut chip, Time::from_us(1));
    assert_eq!([INTR, INTF, INTS].map(|register| read(&mut chip, register)), [0, 1, 1]);
    assert!(chip.cpu.scs.is_pending(IRQ0 + IRQ));
}

/// Table 238: TIMEOUT "must be >= 2x clk_ref_freq/min_clk_tst_freq". An RP2040
/// B1 took a running clk_sys for stopped with a TIMEOUT of 2.6 of its cycles,
/// and not with 3.3. Three cycles of a clk_sys of 12 MHz are three of clk_ref,
/// and of 125 MHz less than one.
#[test]
fn a_timeout_that_a_running_clock_may_not_meet_stops_the_run() {
    let short = "a resus TIMEOUT of less than three cycles of clk_sys";
    let mut chip = chip();
    write(&mut chip, RESUS_CTRL, ENABLE | 1);
    assert_refused(&mut chip, CLK_SYS_CTRL, 0, short);
    assert_refused(&mut chip, RESUS_CTRL, ENABLE, short);
    write(&mut chip, RESUS_CTRL, ENABLE | 2);
    assert_refused(&mut chip, CLK_SYS_CTRL, 0, short);
    write(&mut chip, RESUS_CTRL, ENABLE | 3);
    write(&mut chip, CLK_SYS_CTRL, 0);
}

/// FRCE without ENABLE does nothing, as on an RP2040 B1.
#[test]
fn a_resus_cannot_be_forced_while_the_circuit_is_disabled() {
    let mut chip = chip();
    write(&mut chip, RESUS_CTRL, FRCE | TIMEOUT);
    wait(&mut chip, Time::from_us(1));
    assert_eq!(read(&mut chip, RESUS_STATUS), 0);
    assert_eq!(chip.chip.clock().hz(), 125 * MHZ);
}

/// Disabling the circuit ends a resus as CLEAR does, as on an RP2040 B1.
#[test]
fn disabling_the_circuit_gives_the_system_clock_its_source_back() {
    let mut chip = chip();
    write(&mut chip, RESUS_CTRL, FRCE | ENABLE | TIMEOUT);
    wait(&mut chip, Time::from_us(1));
    write(&mut chip, RESUS_CTRL, TIMEOUT);
    wait(&mut chip, Time::from_us(1));
    assert_eq!(read(&mut chip, RESUS_STATUS), 0);
    assert_eq!(chip.chip.clock().hz(), 125 * MHZ);
}

/// CLK_SYS_DIV does not divide clk_ref after a resuscitation: an RP2040 B1 with
/// a divisor of 2 went on at 12 MHz.
#[test]
fn a_resuscitated_system_clock_is_not_divided() {
    let mut chip = chip();
    write(&mut chip, CLK_SYS_DIV, 2 << 8);
    write(&mut chip, RESUS_CTRL, ENABLE | TIMEOUT);
    write(&mut chip, PLL_PWR, PLL_OFF);
    wait(&mut chip, Time::from_us(3));
    assert_eq!(read(&mut chip, RESUS_STATUS), 1);
    assert_eq!(chip.chip.clock().hz(), 12 * MHZ);
}

/// The datasheet does not say what these do. Tables 239, 254 and 257:
/// CLK_SYS_RESUS_STATUS, INTR and INTS are read-only.
#[test]
fn what_the_datasheet_leaves_open_stops_the_run() {
    let refused = "a forced resus together with CLEAR";
    assert_refused(&mut chip(), RESUS_CTRL, CLEAR | FRCE | ENABLE | TIMEOUT, refused);
    for register in [RESUS_STATUS, INTR, INTS] {
        assert_refused(&mut chip(), register, 0, "a write to a read-only register");
    }
}

/// Tables 238, 239 and 255.
#[test]
fn a_reset_turns_the_circuit_off() {
    let mut chip = chip();
    write(&mut chip, INTE, 1);
    write(&mut chip, RESUS_CTRL, FRCE | ENABLE | TIMEOUT);
    chip.reset(Reset::External).unwrap();
    wait(&mut chip, Time::from_us(10));
    assert_eq!(read(&mut chip, RESUS_CTRL), 0xFF);
    assert_eq!([RESUS_STATUS, INTE, INTS].map(|register| read(&mut chip, register)), [0; 3]);
}
