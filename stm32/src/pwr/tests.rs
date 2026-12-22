//! PWR tests, on a whole STM32C031 whose core sleeps while the test reads and
//! writes registers, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::device;
use crate::testing::in_u1;

const PWR: u32 = 0x4000_7000;
const RCC_APBENR1: u32 = 0x4002_103C;
/// RCC_APBENR1's PWREN. RM0490 rev 6 section 6.4.14.
const PWREN: u32 = 1 << 28;

/// The wake-up pins of the STM32C031, WKUP1 to WKUP4 and WKUP6, by bit of
/// EWUPx, WPx and CWUFx.
///
/// RM0490 rev 6 sections 5.4.3 to 5.4.7 give WKUP5 to the STM32C071 only, and
/// DS13867 rev 4 table 12 has no WKUP5.
const WKUP: u32 = 0b10_1111;

/// The pull registers of the STM32C031's ports with their bits: all of ports A
/// and B, PC15 to PC13, PC7 and PC6, PD3 to PD0, and PF2 to PF0.
///
/// RM0490 rev 6 sections 5.4.8 to 5.4.17.
const PULLS: [(u32, u32); 5] = [
    (reg::PUCRA, 0xFFFF),
    (reg::PUCRB, 0xFFFF),
    (reg::PUCRC, 0xE0C0),
    (reg::PUCRD, 0x000F),
    (reg::PUCRF, 0x0007),
];

/// PWR refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "PWR".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// Sleeps in a WFI loop.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

/// A C031 sleeping in a WFI loop, with PWR's clock enabled.
fn bench() -> Standalone {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    mcu
}

/// Enable PWR's clock, which a reset disables.
fn clock(mcu: &mut Standalone) {
    let apbenr1 = mcu.read(RCC_APBENR1, Size::Word).unwrap();
    mcu.write(RCC_APBENR1, Size::Word, apbenr1 | PWREN).unwrap();
}

fn read(mcu: &mut Standalone, offset: u32) -> Result<u32, Fault> {
    mcu.read(PWR + offset, Size::Word)
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(PWR + offset, Size::Word, value)
}

/// Every pull register, PWR_PUCRx and PWR_PDCRx, with its port's bits.
fn pull_registers() -> impl Iterator<Item = (u32, u32)> {
    PULLS.iter().flat_map(|&(pucr, bits)| [(pucr, bits), (pucr + 4, bits)])
}

/// After power-on, PWR_CR1 has FPD_STOP set and Stop selected, PWR_CR3 has
/// EIWUL set, and the other registers read 0, but PWR_SR2's FLASH_RDY.
///
/// RM0490 rev 6 sections 5.4.1 and 5.4.3 to 5.4.18. Not settled: section
/// 5.4.6 gives PWR_SR2 the reset value 0, and so does ST's SVD, but its
/// FLASH_RDY at 0 means "Flash memory in power-down", while the core runs
/// from it.
#[test]
fn registers_read_their_reset_values_after_power_on() {
    let mut mcu = bench();
    assert_eq!(read(&mut mcu, reg::CR1), Ok(0x0000_0208));
    assert_eq!(read(&mut mcu, reg::CR3), Ok(0x0000_8000));
    assert_eq!(read(&mut mcu, reg::SR2), Ok(FLASH_RDY));
    let zero = [reg::CR4, reg::SR1, reg::SCR, reg::BKP0R, reg::BKP0R + 4, reg::BKP0R + 8];
    for offset in zero.into_iter().chain([reg::BKP3R]).chain(pull_registers().map(|(at, _)| at)) {
        assert_eq!(read(&mut mcu, offset), Ok(0), "{offset:#x}");
    }
}

/// PWR_CR1 keeps the low-power mode that deep sleep would enter and the
/// flash power-down in Stop mode.
///
/// RM0490 rev 6 section 5.4.1.
#[test]
fn cr1_keeps_the_low_power_mode_and_the_flash_power_down_in_stop() {
    let mut mcu = bench();
    for lpms in [LPMS_STOP, LPMS_STANDBY, LPMS_SHUTDOWN, 0b101, 0b110, 0b111] {
        let value = 0x200 | lpms;
        write(&mut mcu, reg::CR1, value).unwrap();
        assert_eq!(read(&mut mcu, reg::CR1), Ok(value), "{lpms:#05b}");
    }
    write(&mut mcu, reg::CR1, CR1_RESET).unwrap();
    assert_eq!(read(&mut mcu, reg::CR1), Ok(CR1_RESET));
}

/// LPMS 001 and 010 are reserved.
///
/// RM0490 rev 6 section 5.4.1.
#[test]
fn reserved_low_power_modes_are_refused() {
    let mut mcu = bench();
    for lpms in [0b001, 0b010] {
        let refusal = refused("a reserved value of PWR_CR1's LPMS");
        assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET | lpms), refusal, "{lpms:#05b}");
    }
    assert_eq!(read(&mut mcu, reg::CR1), Ok(CR1_RESET));
}

/// The reserved bits of PWR_CR1 "must be kept at reset value", and bit 9's
/// is 1.
///
/// RM0490 rev 6 section 5.4.1.
#[test]
fn cr1_reserved_bits_must_keep_their_reset_value() {
    let mut mcu = bench();
    let refusal = refused("a reserved bit of PWR_CR1");
    assert_eq!(write(&mut mcu, reg::CR1, FPD_STOP), refusal);
    assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET | 1 << 4), refusal);
    assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET | 1 << 6), refusal);
}

/// FPD_SLP powers the flash memory down in Sleep mode, which the core
/// enters, and the model does not delay the wake-up for it.
///
/// RM0490 rev 6 sections 5.4.1 and 5.4.6.
#[test]
fn flash_power_down_in_sleep_is_refused() {
    let mut mcu = bench();
    let refusal = refused("PWR_CR1's FPD_SLP, the flash memory powered down in Sleep mode");
    assert_eq!(write(&mut mcu, reg::CR1, CR1_RESET | FPD_SLP), refusal);
}

/// PWR_CR3 keeps EIWUL and APC, and PWR_CR4 the polarities of the wake-up
/// pins.
///
/// RM0490 rev 6 sections 5.4.3 and 5.4.4.
#[test]
fn cr3_and_cr4_keep_what_is_written() {
    let mut mcu = bench();
    for value in [0, APC, EIWUL | APC, EIWUL] {
        write(&mut mcu, reg::CR3, value).unwrap();
        assert_eq!(read(&mut mcu, reg::CR3), Ok(value), "{value:#x}");
    }
    write(&mut mcu, reg::CR4, WKUP).unwrap();
    assert_eq!(read(&mut mcu, reg::CR4), Ok(WKUP));
}

/// An enabled wake-up pin sets its flag in PWR_SR1 on a wake-up condition,
/// which can happen while the chip runs, as Standby is aborted on a flag
/// already set. The model does not set the flags.
///
/// RM0490 rev 6 sections 5.4.3 and 5.4.5, and table 28.
#[test]
fn wake_up_pins_are_refused() {
    let mut mcu = bench();
    let refusal = refused("a wake-up pin enabled in PWR_CR3, whose flag the model does not set");
    for bit in [0, 1, 2, 3, 5] {
        assert_eq!(write(&mut mcu, reg::CR3, EIWUL | 1 << bit), refusal, "EWUP{}", bit + 1);
    }
}

/// The STM32C031 has no WKUP5: its bits in PWR_CR3, PWR_CR4 and PWR_SCR are
/// reserved.
///
/// RM0490 rev 6 sections 5.4.3, 5.4.4 and 5.4.7, and DS13867 rev 4 table 12.
#[test]
fn wkup5_bits_are_reserved() {
    let mut mcu = bench();
    let refusal = refused("a bit in PWR of a wake-up pin that the chip does not have");
    assert_eq!(write(&mut mcu, reg::CR3, 1 << 4), refusal);
    assert_eq!(write(&mut mcu, reg::CR4, 1 << 4), refusal);
    assert_eq!(write(&mut mcu, reg::SCR, 1 << 4), refusal);
}

/// Other reserved bits of PWR_CR3 and PWR_CR4 are refused too.
///
/// RM0490 rev 6 sections 5.4.3 and 5.4.4.
#[test]
fn cr3_and_cr4_reserved_bits_are_refused() {
    let mut mcu = bench();
    assert_eq!(write(&mut mcu, reg::CR3, 1 << 6), refused("a reserved bit of PWR_CR3"));
    assert_eq!(write(&mut mcu, reg::CR3, 1 << 16), refused("a reserved bit of PWR_CR3"));
    assert_eq!(write(&mut mcu, reg::CR4, 1 << 6), refused("a reserved bit of PWR_CR4"));
}

/// The status registers are read-only, and their flags stay clear: SBF is set
/// by Standby, and the wake-up flags by the wake-up pins and the internal
/// wake-up line, none of which the model has.
///
/// RM0490 rev 6 sections 5.4.5 and 5.4.6.
#[test]
fn status_registers_are_read_only() {
    let mut mcu = bench();
    write(&mut mcu, reg::SR1, 0xFFFF_FFFF).unwrap();
    write(&mut mcu, reg::SR2, 0).unwrap();
    assert_eq!(read(&mut mcu, reg::SR1), Ok(0));
    assert_eq!(read(&mut mcu, reg::SR2), Ok(FLASH_RDY));
}

/// PWR_SCR takes CSBF and the CWUFx bits, and reads 0.
///
/// RM0490 rev 6 section 5.4.7.
#[test]
fn scr_takes_its_clear_bits() {
    let mut mcu = bench();
    write(&mut mcu, reg::SCR, CSBF | WKUP).unwrap();
    assert_eq!(read(&mut mcu, reg::SCR), Ok(0));
    assert_eq!(write(&mut mcu, reg::SCR, 1 << 6), refused("a reserved bit of PWR_SCR"));
}

/// The pull registers keep the bits of the STM32C031's pins, [`PULLS`].
///
/// RM0490 rev 6 sections 5.4.8 to 5.4.17. Not settled: section 5.4.16 gives
/// the STM32C031 "only PU2 to PU0" in port F, but DS13867 rev 4 table 12 has
/// a pad PF3 on the 48-pin packages.
#[test]
fn pull_registers_keep_the_bits_of_the_pins() {
    let mut mcu = bench();
    for (offset, bits) in pull_registers() {
        write(&mut mcu, offset, bits).unwrap();
        assert_eq!(read(&mut mcu, offset), Ok(bits), "{offset:#x}");
    }
}

/// The bits of the pins a port lacks are reserved, and so are the upper
/// halves.
///
/// RM0490 rev 6 sections 5.4.8 to 5.4.17.
#[test]
fn pull_registers_refuse_reserved_bits() {
    let mut mcu = bench();
    for (offset, bits) in pull_registers() {
        let what = if offset & 4 == 0 {
            "a reserved bit of PWR_PUCRx"
        } else {
            "a reserved bit of PWR_PDCRx"
        };
        let reserved = !bits & 0xFFFF;
        let bit = if reserved == 0 { 1 << 16 } else { 1 << reserved.trailing_zeros() };
        assert_eq!(write(&mut mcu, offset, bit), refused(what), "{offset:#x}");
    }
    assert_eq!(write(&mut mcu, reg::PUCRF, 1 << 3), refused("a reserved bit of PWR_PUCRx"));
}

/// The STM32C031 has no port E, and no PWR_CR2.
///
/// RM0490 rev 6 sections 5.4.2 and 5.4.19.
#[test]
fn absent_registers_are_not_modelled() {
    let mut mcu = bench();
    for offset in [0x04, 0x40, 0x44] {
        assert!(
            matches!(
                read(&mut mcu, offset),
                Err(Fault::Component {
                    fault: ComponentFault::Peripheral {
                        fault: PeripheralFault::NoModel { .. },
                        ..
                    },
                    ..
                })
            ),
            "{offset:#x}"
        );
    }
}

/// APC applies the pulls of the pull registers. Sections 5.4.8 to 5.4.17
/// do not limit that to Standby and Shutdown, while note 10 of table 27
/// does, so the model refuses APC with a pull set, in either order.
///
/// RM0490 rev 6 sections 5.4.3 and 5.4.8 to 5.4.17, and table 27.
#[test]
fn applied_pulls_are_refused() {
    let refusal = refused(
        "PWR_CR3's APC with a pull set in PWR_PUCRx or PWR_PDCRx, which the manual does not \
         say acts outside Standby and Shutdown",
    );
    let mut mcu = bench();
    write(&mut mcu, reg::PDCRB, 1).unwrap();
    assert_eq!(write(&mut mcu, reg::CR3, EIWUL | APC), refusal);
    let mut mcu = bench();
    write(&mut mcu, reg::CR3, EIWUL | APC).unwrap();
    assert_eq!(write(&mut mcu, reg::PUCRA, 1 << 5), refusal);
    write(&mut mcu, reg::PUCRA, 0).unwrap();
}

/// The backup registers keep 16 bits each.
///
/// RM0490 rev 6 section 5.4.18.
#[test]
fn backup_registers_keep_sixteen_bits() {
    let mut mcu = bench();
    for (x, offset) in (reg::BKP0R..=reg::BKP3R).step_by(4).enumerate() {
        let value = 0xA5A0 | x as u32;
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), Ok(value), "BKP{x}R");
        let refusal = refused("a reserved bit of PWR_BKPxR");
        assert_eq!(write(&mut mcu, offset, 1 << 16), refusal, "BKP{x}R");
    }
}

/// Every reset puts PWR's registers back, the backup registers too: "System
/// reset sets all registers to their reset values except the reset flags in
/// the RCC control/status register 2 (RCC_CSR2) and the registers in the
/// RTC domain."
///
/// RM0490 rev 6 section 6.1.2.
#[test]
fn every_reset_puts_the_registers_back() {
    for cause in [Reset::PowerOn, Reset::External, Reset::Software, Reset::Watchdog] {
        let mut mcu = bench();
        write(&mut mcu, reg::CR1, 0x200 | LPMS_STANDBY).unwrap();
        write(&mut mcu, reg::CR3, APC).unwrap();
        write(&mut mcu, reg::CR4, 1).unwrap();
        write(&mut mcu, reg::BKP0R, 0x1234).unwrap();
        mcu.reset(cause).unwrap();
        clock(&mut mcu);
        assert_eq!(read(&mut mcu, reg::CR1), Ok(CR1_RESET), "{cause:?}");
        assert_eq!(read(&mut mcu, reg::CR3), Ok(CR3_RESET), "{cause:?}");
        assert_eq!(read(&mut mcu, reg::CR4), Ok(0), "{cause:?}");
        assert_eq!(read(&mut mcu, reg::BKP0R), Ok(0), "{cause:?}");
    }
    let mut mcu = bench();
    write(&mut mcu, reg::PUCRC, 1 << 13).unwrap();
    mcu.reset(Reset::External).unwrap();
    clock(&mut mcu);
    assert_eq!(read(&mut mcu, reg::PUCRC), Ok(0));
}

/// Half-word accesses reach either half of a register, and a write keeps the
/// other half.
///
/// RM0490 rev 6 section 5.4: "accessed by half-words (16-bit) or words
/// (32-bit)".
#[test]
fn half_word_accesses_reach_either_half() {
    let mut mcu = bench();
    mcu.write(PWR + reg::BKP0R, Size::Half, 0xBEEF).unwrap();
    assert_eq!(read(&mut mcu, reg::BKP0R), Ok(0xBEEF));
    assert_eq!(mcu.read(PWR + reg::CR3, Size::Half), Ok(0x8000));
    assert_eq!(mcu.read(PWR + reg::CR3 + 2, Size::Half), Ok(0));
    mcu.write(PWR + reg::CR1 + 2, Size::Half, 0).unwrap();
    assert_eq!(read(&mut mcu, reg::CR1), Ok(CR1_RESET));
    let refusal = refused("a reserved bit of PWR_CR1");
    assert_eq!(mcu.write(PWR + reg::CR1 + 2, Size::Half, 1), refusal);
}

/// RM0490 rev 6 section 5.4: half-words or words only.
#[test]
fn byte_accesses_are_refused() {
    let mut mcu = bench();
    let refusal = refused("a byte access to PWR");
    assert_eq!(mcu.read(PWR + reg::CR1, Size::Byte), refusal);
    assert_eq!(mcu.write(PWR + reg::BKP0R, Size::Byte, 0), refusal.map(|_: u32| ()));
}

/// RM0490 rev 6 section 6.4.14: PWREN enables PWR's clock, and is 0 after
/// reset.
#[test]
fn accesses_need_the_clock() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let refusal = refused("PWR with its clock disabled in RCC_APBENR1");
    assert_eq!(read(&mut mcu, reg::CR1), refusal);
}
