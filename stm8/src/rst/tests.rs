//! RST_SR on an STM8S103F3, with programs from 0x8000, where reset goes,
//! without a vector table.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, PeripheralFault};
use microsim_loader::ihex_parse;

use super::{ILLOPF, IWDGF, WWDGF};
use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_u1, named, of_u1};
use crate::{stm8s003, stm8s103, stm8s105, stm8s207};

/// The most cycles a test program runs before it loops.
const MAX_CYCLES: u64 = 10_000;

/// RST_SR. DS6120 rev 15 table 8.
const RST_SR: u32 = 0x50B3;

/// Copies RST_SR to RAM at 0x0000, and runs the illegal opcode 0x75 unless
/// ILLOPF is set.
const ILLEGAL_UNLESS_ILLOPF: &str =
    stm8_asm!("ld a, 0x50B3\n ld 0x0000, a\n and a, #0x04\n jrne loop\n .db 0x75\n loop: jra loop");

/// An STM8S103F3 with `hex` loaded, starting at once.
fn chip(hex: &str) -> Standalone {
    let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu
}

fn rst_sr(mcu: &mut Standalone) -> Result<u32, ComponentFault> {
    mcu.read(RST_SR, Size::Byte).map_err(of_u1)
}

/// A chip that has run the illegal opcode, and been reset for it.
fn after_illegal_opcode() -> Standalone {
    let mut mcu = chip(ILLEGAL_UNLESS_ILLOPF);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu
}

/// RM0016 rev 14 section 8.4.1: ILLOPF, bit 2, "is set by hardware" for an
/// illegal opcode reset (section 8.3.5). The firmware sees it once the
/// chip starts again.
#[test]
fn an_illegal_opcode_reset_sets_illopf() {
    let mut mcu = after_illegal_opcode();
    assert_eq!(ILLOPF, 1 << 2);
    assert_eq!(mcu.mem.peek(0x0000), Some(ILLOPF));
    assert_eq!(rst_sr(&mut mcu), Ok(ILLOPF.into()));
}

/// RM0016 rev 14 section 8.4.1: the flags are "cleared by software writing
/// 1". Writing 0 leaves them, and the reserved bits 7:5 are read-only.
#[test]
fn writing_1_clears_a_flag() {
    let mut mcu = after_illegal_opcode();
    mcu.write(RST_SR, Size::Byte, 0xFB).unwrap();
    assert_eq!(rst_sr(&mut mcu), Ok(ILLOPF.into()));
    mcu.write(RST_SR, Size::Byte, ILLOPF.into()).unwrap();
    assert_eq!(rst_sr(&mut mcu), Ok(0));
}

/// RM0016 rev 14 section 8.3: the flags "are used to identify the last
/// reset source", and NRST, which has none, leaves them as they are.
#[test]
fn a_reset_on_nrst_keeps_the_flags() {
    let mut mcu = after_illegal_opcode();
    let nrst = mcu.pad("NRST").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(nrst, bench, Electrical::PLACEHOLDER);
    let pressed = mcu.time_of_cycle(mcu.cycles() + 10);
    mcu.driver_schedule(driver, Drive::Low, pressed);
    mcu.driver_schedule(driver, Drive::HighZ, pressed + Time::from_us(1));
    mcu.write(0x0000, Size::Byte, 0).unwrap();
    assert_eq!(mcu.advance_to(pressed + Time::from_us(30)), Ok(Stop::Deadline));
    assert_eq!(mcu.mem.peek(0x0000), Some(ILLOPF), "the program ran again");
    assert_eq!(rst_sr(&mut mcu), Ok(ILLOPF.into()));
}

/// RM0016 rev 14 section 8.3: POR has no flag. Not settled: the datasheets
/// give RST_SR's reset value as 0xXX, "Depends on the previous reset
/// source" (DS6120 rev 15, DS7147 rev 10, DS5855 rev 16 and DS5839 rev 13,
/// note 1 of the register map). The model clears the flags at power-on.
#[test]
fn power_on_clears_the_flags() {
    for device in [stm8s003::device(), stm8s103::device(), stm8s105::device(), stm8s207::device()] {
        let config = Config::new(device).params(Param::Typical).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        assert_eq!(rst_sr(&mut mcu), Ok(0), "{}", device.name);
    }
    let mut mcu = after_illegal_opcode();
    mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(rst_sr(&mut mcu), Ok(0));
}

/// RM0016 rev 14 section 8.4.1: IWDGF, bit 1, is set for an independent
/// watchdog reset, and the other flags stay as they are.
#[test]
fn a_watchdog_reset_sets_iwdgf() {
    let mut mcu = after_illegal_opcode();
    mcu.reset(Reset::Watchdog).unwrap();
    assert_eq!(IWDGF, 1 << 1);
    assert_eq!(rst_sr(&mut mcu), Ok((ILLOPF | IWDGF).into()));
}

/// RM0016 rev 14 section 8.4.1: WWDGF, bit 0, is set for a window
/// watchdog reset, and the other flags stay as they are.
#[test]
fn a_window_watchdog_reset_sets_wwdgf() {
    let mut mcu = after_illegal_opcode();
    mcu.reset(Reset::WindowWatchdog).unwrap();
    assert_eq!(WWDGF, 1 << 0);
    assert_eq!(rst_sr(&mut mcu), Ok((ILLOPF | WWDGF).into()));
}

#[test]
fn an_access_wider_than_a_byte_faults() {
    let mut mcu = chip(stm8_asm!("loop: jra loop"));
    assert_eq!(
        mcu.read(RST_SR, Size::Half),
        Err(in_u1(named(
            "RST",
            PeripheralFault::Unmodelled { what: "an access to RST_SR wider than a byte" }
        )))
    );
}
