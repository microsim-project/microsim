//! Tests of NRST in Stop mode.

use super::*;
use crate::stm32u545::nrst_tests::nrst_button;

/// The flag PINRSTF of RCC_CSR (section 11.8.50).
const PINRSTF: u32 = 1 << 26;

/// Pull NRST low for 5 µs.
pub(super) fn nrst_press(b: &mut Bench) -> Result<Stop, Fault> {
    let button = nrst_button(&mut b.mcu);
    b.mcu.drive(button, Drive::Low);
    b.run(Time::from_us(5))?;
    assert!(b.mcu.chip.held_in_reset());
    b.mcu.drive(button, Drive::HighZ);
    b.run(Time::from_us(30))
}

/// RM0456 rev 7 section 11.3.2: a low level on NRST is a system reset. Table
/// 105 has it end Stop 3.
#[test]
fn nrst_ends_every_stop_mode() {
    for lpms in 0..=3 {
        let mut b = stop_3_bench(Param::Typical);
        b.modify(RCC + rcc::CSR, 0, RMVF).stop(lpms);
        assert_eq!(nrst_press(&mut b), Ok(Stop::Deadline));
        assert!(!b.mcu.chip.held_in_reset());
        assert_eq!(b.read(RCC + rcc::CSR) >> 25 << 25, PINRSTF);
        assert_khz(&mut b.mcu, 4_000);
        // The firmware takes the next request.
        b.modify(RCC + AHB2ENR1, 0, 1).set(GO, 1).after(Time::from_us(100));
        assert_eq!(b.read(GO), 0, "Stop {lpms}");
    }
}

/// ES0587 rev 6 section 2.2.12: a "system reset occurs when the MCU is in Stop
/// 2 mode on LDO regulator, with at least, one RAM in power-down", which "may
/// lock the device". It is "not present [...] if the device is supplied by the
/// SMPS regulator" and "in Stop 0, Stop 1, and Stop 3 modes". Table 3: on
/// revision Z only.
#[test]
fn a_reset_in_stop_2_with_a_ram_off_is_a_finding_on_revision_z() {
    // SRAM4PDS, and DC1RAMPDS and PKARAMPDS: "SRAMx, Caches, or peripheral
    // SRAMs".
    const SRAM4: u32 = 1 << 6;
    const DC1: u32 = 1 << 9;
    const PKA: u32 = 1 << 12;
    for (revision, smps, lpms, cr2, strikes) in [
        ("Z", false, 2, SRAM4, true),
        ("Z", false, 2, PRAMPDS, true),
        ("Z", false, 2, DC1, true),
        ("Z", false, 2, PKA, true),
        ("Z", false, 2, 0, false),
        ("Z", false, 1, SRAM4, false),
        ("Z", false, 3, SRAM4, false),
        ("Z", true, 2, SRAM4, false),
        ("Y", false, 2, SRAM4, false),
    ] {
        let mut b = running_on(Config::new(device()).revision(revision).unwrap());
        if smps {
            b.set(PWR + pwr::CR3, REGSEL).after(Time::from_ms(1));
        }
        b.set(PWR + pwr::CR2, cr2).stop(lpms);
        let text = nrst_press(&mut b).err().map(|fault| fault.to_string());
        let found = text.is_some_and(|text| text.contains("ES0587 rev 6 section 2.2.12"));
        assert_eq!(found, strikes, "{revision} {smps} Stop {lpms} {cr2:#x}");
    }
}

/// The same with the chip running: ES0587 rev 6 section 2.2.12 is of a reset
/// "when the MCU is in Stop 2 mode", not of one with it selected.
#[test]
fn a_reset_in_run_mode_with_a_ram_off_is_no_finding() {
    let mut b = running_on(Config::new(device()).revision("Z").unwrap());
    b.set(PWR + pwr::CR2, PRAMPDS).modify(PWR + pwr::CR1, 0b111, 2);
    assert_eq!(nrst_press(&mut b), Ok(Stop::Deadline));
}

/// The IWDG is one of "the reset sources that create this limitation" of ES0587
/// rev 6 section 2.2.12, and a wake-up is none.
#[test]
fn the_iwdg_in_stop_2_with_a_ram_off_is_a_finding_and_a_wake_up_is_not() {
    let off = || {
        let mut b = running_on(Config::new(device()).revision("Z").unwrap());
        b.set(PWR + pwr::CR2, PRAMPDS);
        b
    };
    let mut b = off();
    b.set(IWDG, 0xCCCC).stop(2);
    let text = b.run(Time::from_ms(600)).unwrap_err().to_string();
    assert!(text.contains("ES0587 rev 6 section 2.2.12"), "{text}");
    off().stop(2).press();
}
