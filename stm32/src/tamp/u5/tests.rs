//! TAMP tests, on a whole STM32U545 whose registers the test reads and writes
//! as a debugger would.

use microsim_core::{Component, ComponentFault, Fault};

use super::*;
use crate::rcc::u5::tests as rcc;
use crate::stm32u545::{PART, Standalone};

/// RM0456 rev 7 table 6.
const TAMP_BASE: u32 = 0x4600_7C00;
/// PWR_DBPR, section 10.10.12, whose bit 0 is DBP.
const PWR_DBPR: u32 = 0x4602_0828;
/// RCC_AHB3ENR's PWREN, RCC_APB3ENR's RTCAPBEN and RCC_BDCR, sections 11.8.31,
/// 11.8.36 and 11.8.49.
const AHB3ENR: u32 = 0x4602_0C94;
const PWREN: u32 = 1 << 2;
const APB3ENR: u32 = 0x4602_0CA8;
const RTCAPBEN: u32 = 1 << 21;
const BDCR: u32 = 0x4602_0CF0;
const BDRST: u32 = 1 << 16;

/// TAMP refusing something it does not model.
fn refusal<T>(what: &'static str) -> Result<T, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: "TAMP".into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

/// Enable the clocks of PWR and TAMP and set DBP, which a system reset undoes.
fn enable(mcu: &mut Standalone) {
    for (register, bit) in [(AHB3ENR, PWREN), (APB3ENR, RTCAPBEN)] {
        let old = mcu.read(register, Size::Word).unwrap();
        mcu.write(register, Size::Word, old | bit).unwrap();
    }
    mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
}

fn chip() -> Standalone {
    let mut mcu = rcc::chip();
    enable(&mut mcu);
    mcu
}

fn read(mcu: &mut Standalone, offset: u32) -> Result<u32, Fault> {
    mcu.read(TAMP_BASE + offset, Size::Word)
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(TAMP_BASE + offset, Size::Word, value)
}

/// The backup registers, by their offsets.
fn backup() -> impl Iterator<Item = u32> {
    (reg::BKP0R..=reg::BKP31R).step_by(4)
}

fn assert_all_reset(mcu: &mut Standalone) {
    for register in REGISTERS {
        assert_eq!(read(mcu, register.offset).ok(), register.reset, "{}", register.name);
    }
}

/// RM0456 rev 7 sections 64.7.1 to 64.7.18.
#[test]
fn registers_read_their_reset_values_after_power_on() {
    assert_all_reset(&mut chip());
    assert_eq!(backup().count(), 32);
}

/// RM0456 rev 7 section 64.7.18: "System reset: not affected", and "Backup
/// domain reset value: 0x0000 0000".
#[test]
fn the_backup_registers_keep_their_values_until_a_backup_domain_reset() {
    let mut mcu = chip();
    for offset in backup() {
        write(&mut mcu, offset, !offset).unwrap();
    }
    mcu.reset(Reset::External).unwrap();
    enable(&mut mcu);
    for offset in backup() {
        assert_eq!(read(&mut mcu, offset), Ok(!offset));
    }
    rcc::pass(&mut mcu, Time::from_us(1));
    mcu.write(BDCR, Size::Word, BDRST).unwrap();
    let held = "an access to TAMP while RCC_BDCR's BDRST holds it in reset";
    assert_eq!(read(&mut mcu, reg::BKP0R), refusal(held));
    mcu.write(BDCR, Size::Word, 0).unwrap();
    assert_all_reset(&mut mcu);
    write(&mut mcu, reg::BKP0R, 3).unwrap();
    assert_eq!(read(&mut mcu, reg::BKP0R), Ok(3));
}

/// RM0456 rev 7 section 64.7.18: a power-on reset resets the backup domain
/// (section 11.3.3).
#[test]
fn a_power_on_reset_resets_all_registers() {
    let mut mcu = chip();
    for (offset, value) in
        [(reg::BKP0R, 1), (reg::CR3, 1), (reg::FLTCR, 1), (reg::SECCFGR, BHKLOCK), (reg::IER, 1)]
    {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), Ok(value));
    }
    mcu.reset(Reset::PowerOn).unwrap();
    enable(&mut mcu);
    assert_all_reset(&mut mcu);
}

/// RM0456 rev 7 section 64.4.4: "DBP bit must be set in order to enable TAMP
/// registers write access." What becomes of the write, it does not say.
#[test]
fn a_write_needs_dbp() {
    let mut mcu = chip();
    write(&mut mcu, reg::BKP0R, 5).unwrap();
    mcu.write(PWR_DBPR, Size::Word, 0).unwrap();
    let what = "a write to TAMP while PWR_DBPR's DBP is clear";
    assert_eq!(write(&mut mcu, reg::BKP0R, 1), refusal(what));
    assert_eq!(read(&mut mcu, reg::BKP0R), Ok(5));
}

/// RM0456 rev 7 sections 11.8.36 and 64.7: "The peripheral registers can be
/// accessed by words (32-bit)."
#[test]
fn an_access_needs_rtcapben_and_a_word() {
    let mut mcu = chip();
    let narrow = "an access to TAMP narrower than a word";
    assert_eq!(mcu.read(TAMP_BASE + reg::BKP0R, Size::Byte), refusal(narrow));
    assert_eq!(mcu.write(TAMP_BASE + reg::BKP0R, Size::Half, 0), refusal(narrow));
    let old = mcu.read(APB3ENR, Size::Word).unwrap();
    mcu.write(APB3ENR, Size::Word, old & !RTCAPBEN).unwrap();
    let what = "TAMP with its clock disabled in RCC_APB3ENR (RTCAPBEN)";
    assert_eq!(read(&mut mcu, reg::BKP0R), refusal(what));
}

/// RM0456 rev 7 section 64.7.16: "The monotonic counter increments by one when
/// a write access to this register occurs, regardless of the written value."
#[test]
fn the_monotonic_counter_counts_writes() {
    let mut mcu = chip();
    for (count, value) in [0, 7, u32::MAX].into_iter().enumerate() {
        write(&mut mcu, reg::COUNT1R, value).unwrap();
        assert_eq!(read(&mut mcu, reg::COUNT1R), Ok(count as u32 + 1));
    }
    mcu.reset(Reset::External).unwrap();
    enable(&mut mcu);
    assert_eq!(read(&mut mcu, reg::COUNT1R), Ok(3));
}

/// RM0456 rev 7 section 64.7.16 and table 644: internal tamper 8 is the
/// counter's overflow, at its maximum.
#[test]
fn the_monotonic_counter_stops_at_its_maximum() {
    assert_eq!(count_next(u32::MAX - 1), Ok(u32::MAX));
    let what = "a write to TAMP_COUNT1R at its maximum, which is internal tamper 8";
    assert_eq!(count_next(u32::MAX), Err(PeripheralFault::Unmodelled { what }));
}

/// RM0456 rev 7 section 64.7.9: with BHKLOCK, "The backup registers from
/// TAMP_BKP0R to TAMP_BKP7R cannot be accessed neither in read nor in write",
/// and it "can only be written to 1 by software".
#[test]
fn bhklock_locks_the_first_eight_backup_registers() {
    let mut mcu = chip();
    for offset in backup() {
        write(&mut mcu, offset, offset).unwrap();
    }
    write(&mut mcu, reg::SECCFGR, BHKLOCK | 8).unwrap();
    write(&mut mcu, reg::SECCFGR, 0).unwrap();
    assert_eq!(read(&mut mcu, reg::SECCFGR), Ok(BHKLOCK));
    for (x, offset) in backup().enumerate() {
        assert_eq!(read(&mut mcu, offset), Ok(if x < 8 { 0 } else { offset }), "{x}");
        write(&mut mcu, offset, 1).unwrap();
        assert_eq!(read(&mut mcu, offset), Ok(if x < 8 { 0 } else { 1 }), "{x}");
    }
}

/// RM0456 rev 7 section 64.7.9: "If TZEN = 0, BKPRWSEC\[7:0\], BKPWSEC\[7:0\]
/// and BHKLOCK can be written with nonsecure APB access, and TAMPSEC, CNT1SEC
/// cannot be written." The zones "can be read and written with nonsecure
/// access".
#[test]
fn the_protection_zones_let_all_through_without_trustzone() {
    let mut mcu = chip();
    write(&mut mcu, reg::SECCFGR, TAMPSEC | CNT1SEC | 32 << 16 | 16).unwrap();
    assert_eq!(read(&mut mcu, reg::SECCFGR), Ok(32 << 16 | 16));
    for offset in backup() {
        write(&mut mcu, offset, offset).unwrap();
        assert_eq!(read(&mut mcu, offset), Ok(offset));
    }
    let what = "a protection zone past the backup registers (TAMP_SECCFGR)";
    for value in [33, 33 << 16] {
        assert_eq!(write(&mut mcu, reg::SECCFGR, value), refusal(what));
    }
}

/// RM0456 rev 7 sections 64.7.1 to 64.7.4, 64.7.11 and 64.7.17: the setup of
/// tampers that do not come up in the model is kept, and none sets a flag.
#[test]
fn the_setup_of_the_tampers_is_kept() {
    let mut mcu = chip();
    for (offset, value) in [
        (reg::CR1, 0x05A7_0000),
        (reg::CR2, 0xFF07_00FF),
        (reg::CR3, 0x1DF7),
        (reg::FLTCR, 0xFF),
        (reg::IER, 0x1DF7_00F8),
        (reg::ERCFGR, 1),
    ] {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), Ok(value), "{offset:#X}");
    }
    write(&mut mcu, reg::SCR, 0x1DF7_00FF).unwrap();
    for offset in [reg::SR, reg::MISR, reg::SMISR, reg::ATOR, reg::SCR] {
        assert_eq!(read(&mut mcu, offset), Ok(0));
    }
}

/// RM0456 rev 7 section 64.4.11: "Setting TAMPxIE is not allowed when the
/// corresponding TAMPxMSK is set."
#[test]
fn a_masked_input_has_no_interrupt() {
    let what = "TAMP_IER's TAMPxIE with TAMP_CR2's TAMPxMSK set, which is not allowed";
    let mut mcu = chip();
    write(&mut mcu, reg::CR2, 1 << 18).unwrap();
    write(&mut mcu, reg::IER, 0b11).unwrap();
    assert_eq!(write(&mut mcu, reg::IER, 1 << 2), refusal(what));
    assert_eq!(write(&mut mcu, reg::CR2, 1 << 16), refusal(what));
}

/// The parts of RM0456 rev 7 chapter 64 without a model.
#[test]
fn what_is_not_modelled_is_refused() {
    let inputs = "the tamper inputs (TAMP_CR1 TAMPxE)";
    let erase = "erasing or blocking the backup registers and SRAM2 (TAMP_CR2 BKERASE, BKBLOCK)";
    let calendar = "internal tamper 5, the calendar's overflow (TAMP_CR1 ITAMP5E)";
    let watchdogs =
        "internal tampers 7, 12 and 13, ADC4's watchdogs (TAMP_CR1 ITAMP7E, 12E and 13E)";
    let mut mcu = chip();
    for (offset, value, what) in [
        (reg::CR1, 1 << 0, inputs),
        (reg::CR1, 1 << 7, inputs),
        (reg::CR1, 1 << 20, calendar),
        (reg::CR1, 1 << 22, watchdogs),
        (reg::CR1, 1 << 27, watchdogs),
        (reg::CR1, 1 << 28, watchdogs),
        (reg::CR1, 1 << 19, RESERVED),
        (reg::CR2, 1 << 23, erase),
        (reg::CR2, 1 << 22, erase),
        (reg::CR2, 1 << 19, RESERVED),
        (reg::CR3, 1 << 3, RESERVED),
        (reg::FLTCR, 1 << 8, RESERVED),
        (reg::ATCR1, 0x0007_0001, "active tamper detection (TAMP_ATCR1)"),
        (reg::ATSEEDR, 0, "active tamper detection (TAMP_ATSEEDR)"),
        (reg::ATCR2, 1, "active tamper detection (TAMP_ATCR2)"),
        (reg::SECCFGR, 1 << 24, RESERVED),
        (reg::PRIVCFGR, 1 << 31, "privileged access only to TAMP (TAMP_PRIVCFGR)"),
        (reg::IER, 1 << 25, RESERVED),
        (reg::SCR, 1 << 8, RESERVED),
        (reg::ERCFGR, 1 << 1, RESERVED),
    ] {
        assert_eq!(write(&mut mcu, offset, value), refusal(what), "{offset:#X} {value:#X}");
    }
    for (offset, value) in [(reg::ATCR1, ATCR1_RESET), (reg::ATCR2, 0), (reg::PRIVCFGR, 0)] {
        write(&mut mcu, offset, value).unwrap();
    }
}
