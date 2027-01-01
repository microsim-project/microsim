//! The RP2350's power manager, and what else the boot ROM uses as it starts:
//! ACCESSCTRL, SYSCFG and the USB controller's RAM.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_riscv::Size::{Byte, Half, Word};
use microsim_rp::rp2350::Standalone;

use crate::rp2350::{CLR, SET, XOR, asm, chip, in_peripheral, run, unmodelled, with, x};

const POWMAN: u32 = 0x4010_0000;
const BADPASSWD: u32 = POWMAN;
const VREG_CTRL: u32 = POWMAN + 0x04;
const CHIP_RESET: u32 = POWMAN + 0x2C;
const WDSEL: u32 = POWMAN + 0x30;
const STATE: u32 = POWMAN + 0x38;
const TIMER: u32 = POWMAN + 0x88;
const PWRUP0: u32 = POWMAN + 0x8C;
const BOOTDIS: u32 = POWMAN + 0xA8;
const SCRATCH0: u32 = POWMAN + 0xB0;
const BOOT3: u32 = POWMAN + 0xDC;
const PASSWORD: u32 = 0x5AFE_0000;

const HAD_POR: u32 = 1 << 16;
const HAD_RUN_LOW: u32 = 1 << 18;
const HAD_WATCHDOG_RESET_PSM: u32 = 1 << 28;
const RESCUE_FLAG: u32 = 1 << 4;
const DOUBLE_TAP: u32 = 1;

const RESETS: u32 = 0x4002_0000;
const SYSCFG_BIT: u32 = 1 << 20;
const USBCTRL_BIT: u32 = 1 << 28;

const ACCESSCTRL: u32 = 0x4006_0000;
const GPIO_NSMASK0: u32 = ACCESSCTRL + 0x0C;
const CFGRESET: u32 = ACCESSCTRL + 0x08;

const SYSCFG: u32 = 0x4000_8000;
const AUXCTRL: u32 = SYSCFG + 0x14;

const DPRAM: u32 = 0x5010_0000;

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

/// Have the watchdog of `mcu` reset all that the power-on state machine can.
fn watchdog_reset(mcu: &mut Standalone) {
    mcu.write(0x4001_8008, Word, 0x1FF_FFFF).unwrap();
    mcu.write(0x400D_8000, Word, 1 << 31).unwrap();
    let until = mcu.now() + Time::from_us(2);
    mcu.advance_to(until).unwrap();
    assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Watchdog));
}

/// Section 6.4: "Writes to protected registers that don't include the password
/// are ignored, setting a flag in the BADPASSWD register." Table 510: the flag
/// is cleared by a write of 1, which needs the password too.
#[test]
fn a_write_without_the_password_is_ignored() {
    let mut mcu = chip();
    for (addr, value) in [
        (BOOTDIS, 2),
        (BOOTDIS, 0x5AFF_0002),
        (BOOTDIS + SET, 2),
        (PWRUP0 + CLR, 0x3F),
        (PWRUP0 + XOR, 0x3F),
        // Which would be a fault.
        (STATE, 0xF << 4),
    ] {
        mcu.write(addr, Word, value).unwrap();
        assert_eq!(read(&mut mcu, BADPASSWD), 1, "{addr:#x}");
        assert_eq!([BOOTDIS, PWRUP0].map(|register| read(&mut mcu, register)), [0, 0x3F]);
        mcu.write(BADPASSWD, Word, 1).unwrap();
        assert_eq!(read(&mut mcu, BADPASSWD), 1);
        mcu.write(BADPASSWD, Word, PASSWORD | 1).unwrap();
        assert_eq!(read(&mut mcu, BADPASSWD), 0);
    }
}

/// Section 6.4: "Reads from protected registers don't return the password". The
/// aliases take it too, as the boot ROM uses them.
#[test]
fn a_write_with_the_password_changes_the_register() {
    let mut mcu = chip();
    mcu.write(PWRUP0, Word, PASSWORD | 0x1BF).unwrap();
    assert_eq!(read(&mut mcu, PWRUP0), 0x1BF);
    mcu.write(PWRUP0 + CLR, Word, PASSWORD | 0x40 | 0xF).unwrap();
    assert_eq!(read(&mut mcu, PWRUP0), 0x1B0);
    mcu.write(PWRUP0 + SET, Word, PASSWORD | 1).unwrap();
    mcu.write(PWRUP0 + XOR, Word, PASSWORD | 3).unwrap();
    assert_eq!(read(&mut mcu, PWRUP0), 0x1B2);
    assert_eq!(read(&mut mcu, BADPASSWD), 0);
}

/// Section 6.4: the scratch registers and the boot vector "are unprotected and
/// have 32-bit write access".
#[test]
fn the_scratch_registers_take_no_password() {
    let mut mcu = chip();
    for addr in (SCRATCH0..=BOOT3).step_by(4) {
        assert_eq!(read(&mut mcu, addr), 0);
        mcu.write(addr, Word, 0xB007_0000 | addr).unwrap();
        assert_eq!(read(&mut mcu, addr), 0xB007_0000 | addr);
    }
    assert_eq!(read(&mut mcu, BADPASSWD), 0);
}

/// Table 521 has a bit for each cause of "the last reset". Table 560: only the
/// power-on reset clears DOUBLE_TAP, the watchdog's by the power-on state
/// machine changes nothing here, and all others clear the scratch registers.
#[test]
fn chip_reset_says_what_reset_the_chip() {
    let mut mcu = with(asm!("1: addi a0, a0, 1\nj 1b"));
    assert_eq!(read(&mut mcu, CHIP_RESET), HAD_POR);
    mcu.write(CHIP_RESET + SET, Word, PASSWORD | DOUBLE_TAP).unwrap();
    // The debugger's flag is clear.
    mcu.write(CHIP_RESET, Word, PASSWORD | RESCUE_FLAG | DOUBLE_TAP).unwrap();
    mcu.write(SCRATCH0, Word, 0x1234_5678).unwrap();
    watchdog_reset(&mut mcu);
    assert_eq!(read(&mut mcu, CHIP_RESET), HAD_WATCHDOG_RESET_PSM | DOUBLE_TAP);
    assert_eq!(read(&mut mcu, SCRATCH0), 0x1234_5678);
    mcu.reset(Reset::External).unwrap();
    assert_eq!(read(&mut mcu, CHIP_RESET), HAD_RUN_LOW | DOUBLE_TAP);
    assert_eq!(read(&mut mcu, SCRATCH0), 0);
    mcu.write(CHIP_RESET + CLR, Word, PASSWORD | DOUBLE_TAP).unwrap();
    assert_eq!(read(&mut mcu, CHIP_RESET), HAD_RUN_LOW);
    mcu.write(CHIP_RESET, Word, PASSWORD | DOUBLE_TAP).unwrap();
    mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(read(&mut mcu, CHIP_RESET), HAD_POR);
}

/// Table 552: NEXT "can be set but not cleared by software", and NOW is cleared
/// by a write of 1. They tell the boot ROM to ignore the boot vector "following
/// the next PSM reset".
#[test]
fn the_boot_vector_is_disabled_from_the_next_reset_on() {
    let mut mcu = with(asm!("1: addi a0, a0, 1\nj 1b"));
    mcu.write(BOOTDIS, Word, PASSWORD | 2).unwrap();
    mcu.write(BOOTDIS, Word, PASSWORD).unwrap();
    assert_eq!(read(&mut mcu, BOOTDIS), 2);
    watchdog_reset(&mut mcu);
    assert_eq!(read(&mut mcu, BOOTDIS), 1);
    mcu.write(BOOTDIS, Word, PASSWORD | 1).unwrap();
    assert_eq!(read(&mut mcu, BOOTDIS), 0);
}

/// Table 524: in CURRENT "0 = powered up", and a chip that runs from its SRAM
/// has every domain on. The boot ROM requests that again.
#[test]
fn every_power_domain_is_on() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, STATE), 0);
    mcu.write(STATE, Word, PASSWORD).unwrap();
    assert_eq!(read(&mut mcu, STATE), 0);
}

#[test]
fn what_the_power_manager_does_else_is_not_modelled() {
    let expected = [
        (STATE, 0x80, "a power domain that is powered down"),
        (WDSEL, 1, "a chip-level reset by the watchdog, which WDSEL of POWMAN selects"),
        (TIMER, 2, "the always-on timer"),
        (PWRUP0, 0x40, "a pin that wakes the chip from a low-power state"),
    ];
    for (addr, value, what) in expected {
        let stopped = unmodelled(chip().write(addr, Word, PASSWORD | value));
        assert_eq!(stopped, ("POWMAN".into(), what), "{addr:#x}");
    }
    let stopped = in_peripheral(chip().read(VREG_CTRL, Word));
    let fault = PeripheralFault::NoModel { register: Some("VREG_CTRL".into()), offset: 4 };
    assert_eq!(stopped, ("POWMAN".into(), fault));
}

/// Section 10.6.1: "Writes with the upper 16 bits not equal to 0xacce both fail
/// and return a bus fault", but for GPIO_NSMASK0 and GPIO_NSMASK1. Table 947:
/// CFGRESET clears itself.
#[test]
fn accessctrl_needs_its_password() {
    let mut mcu = chip();
    mcu.write(CFGRESET, Word, 0xACCE_0001).unwrap();
    assert_eq!(read(&mut mcu, CFGRESET), 0);
    for addr in [CFGRESET, CFGRESET + SET, ACCESSCTRL + 0x14] {
        let stopped = in_peripheral(mcu.write(addr, Word, 0xACCF_0001));
        assert_eq!(stopped, ("ACCESSCTRL".into(), PeripheralFault::BadDataAddress { addr }));
    }
    for (addr, name, offset) in
        [(ACCESSCTRL + 0x14, "ROM", 0x14), (GPIO_NSMASK0, "GPIO_NSMASK0", 0xC)]
    {
        let stopped = in_peripheral(mcu.write(addr, Word, 0xACCE_0000));
        let fault = PeripheralFault::NoModel { register: Some(name.into()), offset };
        assert_eq!(stopped, ("ACCESSCTRL".into(), fault));
    }
}

/// Table 1435: bit 0 of AUXCTRL is "Force POWMAN clock to switch to LPOSC".
#[test]
fn syscfg_has_only_the_bit_for_the_power_managers_clock() {
    let mut mcu = chip();
    mcu.write(RESETS + CLR, Word, SYSCFG_BIT).unwrap();
    mcu.write(AUXCTRL + SET, Word, 1).unwrap();
    assert_eq!(read(&mut mcu, AUXCTRL), 1);
    let what = "a bit of AUXCTRL other than the one for POWMAN's clock";
    assert_eq!(unmodelled(mcu.write(AUXCTRL, Word, 2)), ("SYSCFG".into(), what));
}

/// The boot ROM writes it while RESETS holds SYSCFG, before it switches the
/// architecture. What becomes of the write the datasheet does not tell.
// TODO: read AUXCTRL after that on hardware.
#[test]
fn the_write_of_the_boot_rom_to_syscfg_in_reset_is_lost() {
    let mut mcu = chip();
    mcu.write(AUXCTRL, Word, 1).unwrap();
    assert!(mcu.write(AUXCTRL, Word, 2).is_err());
    mcu.write(RESETS + CLR, Word, SYSCFG_BIT).unwrap();
    assert_eq!(read(&mut mcu, AUXCTRL), 0);
}

/// Section 12.7.1.1.3: "The USB DPRAM supports 32-bit, 16-bit and 8-bit reads
/// and writes", and "Before accessing the DPRAM, you must take the USB
/// controller out of reset."
#[test]
fn the_usb_controllers_ram_holds_data() {
    let mut mcu = chip();
    let what = "an access to the USB controller's RAM while RESETS holds it in reset";
    assert_eq!(unmodelled(mcu.read(DPRAM, Word)), ("USBCTRL_DPRAM".into(), what));
    mcu.write(RESETS + CLR, Word, USBCTRL_BIT).unwrap();
    // The boot ROM reads there to give the write time.
    assert_eq!(read(&mut mcu, RESETS + CLR), 0x0FFF_FFFF);
    mcu.write(DPRAM + 0xFFC, Word, 0x1234_5678).unwrap();
    mcu.write(DPRAM + 0xFFC, Byte, 0x9A).unwrap();
    mcu.write(DPRAM + 0xFFE, Half, 0xBCDE).unwrap();
    assert_eq!(mcu.read(DPRAM + 0xFFC, Word), Ok(0xBCDE_569A));
    assert_eq!(mcu.read(DPRAM + 0xFFD, Byte), Ok(0x56));
    assert_eq!(mcu.read(DPRAM + 0xFFE, Half), Ok(0xBCDE));
    mcu.reset(Reset::External).unwrap();
    mcu.write(RESETS + CLR, Word, USBCTRL_BIT).unwrap();
    assert_eq!(mcu.read(DPRAM + 0xFFC, Word), Ok(0xBCDE_569A));
}

/// Table 1312: PULLDOWN_EN is 1 after reset, and TRANSCEIVER_PD is bit 18. The
/// Pico SDK sets it as it starts.
#[test]
fn the_usb_controller_can_only_be_powered_down() {
    let mut mcu = chip();
    let sie_ctrl = 0x5011_004C;
    mcu.write(RESETS + CLR, Word, USBCTRL_BIT).unwrap();
    assert_eq!(mcu.read(sie_ctrl, Word), Ok(1 << 15));
    mcu.write(sie_ctrl + SET, Word, 1 << 18).unwrap();
    assert_eq!(mcu.read(sie_ctrl, Word), Ok(1 << 18 | 1 << 15));
    let what = "a use of the USB controller other than to power its transceiver down";
    // PULLUP_EN.
    let stopped = mcu.write(sie_ctrl + SET, Word, 1 << 16);
    assert_eq!(unmodelled(stopped), ("USBCTRL_REGS".into(), what));
}

/// Section 12.7.1.1.3: fetching "instructions from USB DPRAM unconditionally
/// returns a bus error response".
#[test]
fn a_jump_to_the_usb_controllers_ram_raises_an_instruction_fault() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x40023
        lui a1, 0x10000
        sw a1, 0(a0)
        lui a0, 0x50100
        jr a0
        .p2align 2
    trap:
        csrr a1, mcause
        csrr a2, mepc
        j .
        "
    ));
    assert_eq!((x(&mcu, 11), x(&mcu, 12)), (1, DPRAM));
}
