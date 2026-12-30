//! Tests of the pin NRST: RM0456 rev 7 section 11.3.2 and DS14216 rev 5 section
//! 5.3.16.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::rcc::u5::{RMVF, reg as rcc};

/// RCC, and the flags PINRSTF, BORRSTF and SFTRSTF of its RCC_CSR (section
/// 11.8.50).
const RCC: u32 = 0x4602_0C00;
const PINRSTF: u32 = 1 << 26;
const BORRSTF: u32 = 1 << 27;
const SFTRSTF: u32 = 1 << 28;

/// Asks for a software reset once 0x2000_0000 is not 0, which it clears.
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x20000000
        ldr r1, =0xE000ED0C   @ AIRCR
        ldr r2, =0x05FA0004   @ SYSRESETREQ
        movs r3, #0
    wait:
        ldr r4, [r0]
        cmp r4, #0
        beq wait
        str r3, [r0]
        dsb
        str r2, [r1]
        b .
    "
);

/// A driver of the board's on NRST, which lets it go.
pub(crate) fn nrst_button(mcu: &mut Standalone) -> DriverId {
    let nrst = mcu.pad("NRST").unwrap();
    let bench = mcu.sim.component_add("button", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(nrst, bench, Electrical::PLACEHOLDER)
}

/// The chip of `config`, running [`FIRMWARE`].
fn chip(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    mcu
}

fn pass(mcu: &mut Standalone, time: Time) {
    let end = mcu.sim.now() + time;
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
}

fn nrst(mcu: &Standalone) -> Level {
    mcu.nets().level(mcu.pad("NRST").unwrap())
}

/// The reset flags of RCC_CSR.
fn flags(mcu: &mut Standalone) -> u32 {
    mcu.read(RCC + rcc::CSR, Size::Word).unwrap() >> 25 << 25
}

fn flags_clear(mcu: &mut Standalone) {
    let csr = mcu.read(RCC + rcc::CSR, Size::Word).unwrap();
    mcu.write(RCC + rcc::CSR, Size::Word, csr | RMVF).unwrap();
}

/// The reset sources "act on the NRST pin and this pin is always kept low
/// during the delay phase". DS14216 rev 5 table 34: tRSTTEMPO is 900 µs at
/// most.
#[test]
fn nrst_is_low_after_power_on_and_pulled_up_after() {
    let config = Config::new(device()).param("tRSTTEMPO", "900 us").unwrap();
    let mut mcu = chip(config);
    pass(&mut mcu, Time::from_us(899));
    assert_eq!((nrst(&mcu), mcu.chip.held_in_reset()), (Level::Low, true));
    pass(&mut mcu, Time::from_us(2));
    assert_eq!((nrst(&mcu), mcu.chip.held_in_reset()), (Level::High, false));
    assert_eq!(flags(&mut mcu), BORRSTF | PINRSTF);
}

/// A board that holds NRST low keeps the chip in the reset after power-on.
#[test]
fn nrst_held_low_at_power_on_keeps_the_chip_in_reset() {
    let mut mcu = chip(Config::new(device()));
    let button = nrst_button(&mut mcu);
    mcu.drive(button, Drive::Low);
    pass(&mut mcu, Time::from_ms(5));
    assert!(mcu.chip.held_in_reset());
    mcu.drive(button, Drive::HighZ);
    pass(&mut mcu, Time::from_us(2));
    assert!(!mcu.chip.held_in_reset());
}

/// "A system reset is generated when [...] a low level on the NRST pin
/// (external reset)", and lasts "while the NRST pin is asserted low".
#[test]
fn a_low_level_on_nrst_holds_the_chip_in_reset() {
    let mut mcu = chip(Config::new(device()).skip_start_up());
    let button = nrst_button(&mut mcu);
    pass(&mut mcu, Time::from_us(10));
    flags_clear(&mut mcu);
    assert_eq!(flags(&mut mcu), 0);
    mcu.drive(button, Drive::Low);
    pass(&mut mcu, Time::from_ms(1));
    assert!(mcu.chip.held_in_reset());
    mcu.drive(button, Drive::HighZ);
    pass(&mut mcu, Time::from_us(2));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(flags(&mut mcu), PINRSTF);
}

/// "The pulse generator guarantees a minimum reset pulse duration of 20 µs for
/// each internal reset source."
#[test]
fn a_software_reset_drives_nrst_low_for_20_us() {
    let mut mcu = chip(Config::new(device()).skip_start_up());
    pass(&mut mcu, Time::from_us(10));
    flags_clear(&mut mcu);
    mcu.write(0x2000_0000, Size::Word, 1).unwrap();
    pass(&mut mcu, Time::from_us(50));
    let history = mcu.nets().history(mcu.pad("NRST").unwrap());
    let [.., (fell, Level::Low), (rose, Level::High)] = history[..] else {
        panic!("NRST did not go low and high: {history:?}")
    };
    let low = rose - fell;
    assert!(Time::from_us(20) <= low && low < Time::from_ns(20_500), "{low:?}");
    assert_eq!(flags(&mut mcu), SFTRSTF | PINRSTF);
}

/// DS14216 rev 5 table 102: an "NRST input not-filtered pulse" is 330 ns at
/// least, from a VDD of 1.71 V.
#[test]
fn a_pulse_on_nrst_shorter_than_330_ns_is_a_finding() {
    for (ns, finds) in [(329, true), (330, false)] {
        let mut mcu = chip(Config::new(device()).skip_start_up());
        let button = nrst_button(&mut mcu);
        mcu.sim.allow(FindingKind::PulseDuration);
        let fell = Time::from_us(20);
        mcu.driver_schedule(button, Drive::Low, fell);
        mcu.driver_schedule(button, Drive::HighZ, fell + Time::from_ns(ns));
        pass(&mut mcu, Time::from_us(50));
        assert_eq!(mcu.sim.findings().len(), usize::from(finds), "{ns} ns");
        assert_eq!(flags(&mut mcu) & PINRSTF, PINRSTF);
    }
}
