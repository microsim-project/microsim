//! DBG tests, on a whole STM32C031 whose core sleeps while the test reads and
//! writes registers, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::device;
use crate::testing::in_u1;

const DBG: u32 = 0x4001_5800;
const RCC_APBENR1: u32 = 0x4002_103C;
/// RCC_APBENR1's DBGEN. RM0490 rev 6 section 6.4.14.
const DBGEN: u32 = 1 << 27;

/// DBG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "DBG".into(),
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

/// A C031 sleeping in a WFI loop, with DBG's clock enabled.
fn bench() -> Standalone {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    clock(&mut mcu);
    mcu
}

/// Enable DBG's clock, which a reset disables.
fn clock(mcu: &mut Standalone) {
    let apbenr1 = mcu.read(RCC_APBENR1, Size::Word).unwrap();
    mcu.write(RCC_APBENR1, Size::Word, apbenr1 | DBGEN).unwrap();
}

fn read(mcu: &mut Standalone, offset: u32) -> Result<u32, Fault> {
    mcu.read(DBG + offset, Size::Word)
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(DBG + offset, Size::Word, value)
}

/// DBG_IDCODE gives the STM32C031's DEV_ID, 0x453, revision Z's REV_ID,
/// 0x1001, and 0b0110 in its reserved bits 15:12.
///
/// RM0490 rev 6 section 30.10.1 and table 178, and ES0568 rev 4 table 2.
/// Not settled: ST's SVD gives DBG_IDCODE the reset value 0x1000_0453,
/// revision A's REV_ID with bits 15:12 at 0. Revision Z is the one without
/// the limitations of ES0568 rev 4 table 3 that only revision A has, such
/// as "First SRAM access after reset fails" (section 2.2.5), which the model
/// does not have either.
#[test]
fn idcode_gives_the_device_and_its_revision() {
    let mut mcu = bench();
    assert_eq!(read(&mut mcu, reg::IDCODE), Ok(0x1001_6453));
}

/// RM0490 rev 6 section 30.10.1: "This read-only register".
#[test]
fn idcode_is_read_only() {
    let mut mcu = bench();
    write(&mut mcu, reg::IDCODE, 0).unwrap();
    assert_eq!(read(&mut mcu, reg::IDCODE), Ok(0x1001_6453));
}

/// DBG_CR and the freeze registers read as 0 after power-on, and keep what is
/// written to them.
///
/// RM0490 rev 6 sections 30.10.2 to 30.10.4.
#[test]
fn cr_and_the_freeze_registers_keep_what_is_written() {
    let mut mcu = bench();
    let values = [
        (reg::CR, DBG_STOP | DBG_STANDBY),
        (reg::APB_FZ1, DBG_TIM3_STOP | DBG_RTC_STOP | DBG_WWDG_STOP | DBG_IWDG_STOP),
        (reg::APB_FZ1, DBG_I2C1_SMBUS_TIMEOUT),
        (reg::APB_FZ2, DBG_TIM1_STOP | DBG_TIM14_STOP | DBG_TIM16_STOP | DBG_TIM17_STOP),
    ];
    for (offset, value) in values {
        assert_eq!(read(&mut mcu, offset), Ok(0), "{offset:#x} at power-on");
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), Ok(value), "{offset:#x}");
        write(&mut mcu, offset, 0).unwrap();
    }
}

/// DBG_CR and the freeze registers are "asynchronously reset by the POR, but
/// not affected by the system reset".
///
/// RM0490 rev 6 sections 30.10.2 to 30.10.4.
#[test]
fn only_a_power_on_reset_clears_cr_and_the_freeze_registers() {
    let mut mcu = bench();
    write(&mut mcu, reg::CR, DBG_STOP).unwrap();
    write(&mut mcu, reg::APB_FZ1, DBG_IWDG_STOP).unwrap();
    write(&mut mcu, reg::APB_FZ2, DBG_TIM1_STOP).unwrap();
    for cause in [Reset::External, Reset::Software, Reset::Watchdog] {
        mcu.reset(cause).unwrap();
        clock(&mut mcu);
        assert_eq!(read(&mut mcu, reg::CR), Ok(DBG_STOP), "{cause:?}");
        assert_eq!(read(&mut mcu, reg::APB_FZ1), Ok(DBG_IWDG_STOP), "{cause:?}");
        assert_eq!(read(&mut mcu, reg::APB_FZ2), Ok(DBG_TIM1_STOP), "{cause:?}");
    }
    mcu.reset(Reset::PowerOn).unwrap();
    clock(&mut mcu);
    for offset in [reg::CR, reg::APB_FZ1, reg::APB_FZ2] {
        assert_eq!(read(&mut mcu, offset), Ok(0), "{offset:#x}");
    }
}

/// Bit 0 of DBG_CR is reserved, and so are the freeze bits of TIM2 and TIM15,
/// which only other parts of the series have.
///
/// RM0490 rev 6 sections 30.10.2 to 30.10.4.
#[test]
fn reserved_bits_are_refused() {
    let mut mcu = bench();
    assert_eq!(write(&mut mcu, reg::CR, 1), refused("a reserved bit of DBG_CR"));
    let fz1 = refused("a reserved bit of DBG_APB_FZ1");
    assert_eq!(write(&mut mcu, reg::APB_FZ1, DBG_TIM2_STOP), fz1);
    assert_eq!(write(&mut mcu, reg::APB_FZ1, 1 << 22), fz1);
    let fz2 = refused("a reserved bit of DBG_APB_FZ2");
    assert_eq!(write(&mut mcu, reg::APB_FZ2, DBG_TIM15_STOP), fz2);
    assert_eq!(write(&mut mcu, reg::APB_FZ2, 1 << 12), fz2);
}

/// RM0490 rev 6 sections 30.10.1 to 30.10.4: "Only 32-bit access
/// supported."
#[test]
fn accesses_narrower_than_a_word_are_refused() {
    let mut mcu = bench();
    let refusal = refused("an access to DBG narrower than a word");
    assert_eq!(mcu.read(DBG, Size::Half), refusal);
    assert_eq!(mcu.write(DBG + reg::CR, Size::Byte, 0), refusal.map(|_: u32| ()));
}

/// RM0490 rev 6 section 6.4.14: DBGEN enables DBG's clock, and is 0 after
/// reset.
#[test]
fn accesses_need_the_clock() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let refusal = refused("DBG with its clock disabled in RCC_APBENR1");
    assert_eq!(read(&mut mcu, reg::IDCODE), refusal);
}
