//! POWER, APPROTECT and reset. 4413_417 v1.11 sections 5.3 and 4.8.2.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;

use crate::chip::{Bus, idle, run, word};

const POWER: u32 = 0x4000_0000;
const RESETREAS: u32 = POWER + 0x400;
const POFCON: u32 = POWER + 0x510;
const GPREGRET: u32 = POWER + 0x51C;
const GPREGRET2: u32 = POWER + 0x520;
const FORCEPROTECT: u32 = POWER + 0x550;
const DISABLE: u32 = POWER + 0x558;
const DCDCEN: u32 = POWER + 0x578;
const DCDCEN0: u32 = POWER + 0x580;

/// RAM[n].POWER.
const fn ram(n: u32) -> u32 {
    POWER + 0x900 + 0x10 * n
}

/// Section 5.3.7.11: RESETPIN is bit 0, DOG bit 1 and SREQ bit 2. "If none of
/// the reset sources are flagged, this indicates that the chip was reset from
/// the on-chip reset generator, which will indicate a power-on-reset or a
/// brownout reset."
#[test]
fn resetreas_says_what_reset_the_chip() {
    assert_eq!(idle().get(RESETREAS), 0);
    for (cause, reason) in [
        (Reset::External, 1),
        (Reset::Watchdog, 2),
        (Reset::Software, 4),
        (Reset::PowerOn, 0),
        (Reset::BrownOut, 0),
    ] {
        let mut mcu = idle();
        mcu.reset(cause).unwrap();
        assert_eq!(mcu.get(RESETREAS), reason, "{cause:?}");
    }
}

/// "Unless cleared, the RESETREAS register will be cumulative. A field is
/// cleared by writing '1' to it."
#[test]
fn resetreas_gathers_reasons_until_they_are_cleared() {
    let mut mcu = idle();
    mcu.reset(Reset::Software).unwrap();
    mcu.reset(Reset::Watchdog).unwrap();
    assert_eq!(mcu.get(RESETREAS), 0b110);
    mcu.set(RESETREAS, 0b010);
    assert_eq!(mcu.get(RESETREAS), 0b100);
    mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(mcu.get(RESETREAS), 0);
}

/// Section 5.3.6.4: "A soft reset is generated when the SYSRESETREQ bit of the
/// application interrupt and reset control register (AIRCR) in the ARM core is
/// set." The RAM "is never reset".
#[test]
fn firmware_can_reset_the_chip() {
    let (mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m4",
        base = "0x0",
        "
            .word 0x20040000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, =0x20000000
            ldr r2, [r1]
            adds r2, #1
            str r2, [r1]
            ldr r3, [r0, #0x400] @ RESETREAS
            str r3, [r1, #4]
            cmp r2, #3
            beq .
            ldr r0, =0xE000ED0C
            ldr r1, =0x05FA0004
            str r1, [r0]
            dsb
            b .
        "
    ));
    assert!(stop.is_ok(), "{stop:?}");
    assert_eq!([word(&mcu, 0x2000_0000), word(&mcu, 0x2000_0004)], [3, 4]);
}

/// Section 5.3.6.8: the retained registers are reset by the watchdog, the pin
/// and the supply, and not by a soft reset. GPREGRET and GPREGRET2 are 8 bits
/// each (sections 5.3.7.16 and 5.3.7.17), and "RAM[n].POWER are retained
/// registers" (section 5.3.3).
#[test]
fn a_soft_reset_leaves_the_retained_registers() {
    for (cause, kept) in [
        (Reset::Software, true),
        (Reset::External, false),
        (Reset::Watchdog, false),
        (Reset::BrownOut, false),
        (Reset::PowerOn, false),
    ] {
        let mut mcu = idle();
        mcu.set(GPREGRET, 0x57);
        mcu.set(GPREGRET2, 0xA9);
        mcu.set(ram(3) + 4, 0x3_0000);
        mcu.set(DCDCEN, 1);
        mcu.reset(cause).unwrap();
        let registers = [GPREGRET, GPREGRET2, ram(3), DCDCEN].map(|register| mcu.get(register));
        let kept = if kept { [0x57, 0xA9, 0x3_FFFF, 0] } else { [0, 0, 0xFFFF, 0] };
        assert_eq!(registers, kept, "{cause:?}");
    }
}

/// Section 4.8.2: "APPROTECT.DISABLE is reset after pin reset, power or
/// brownout reset, watchdog reset, or wake from System OFF", and
/// "APPROTECT.FORCEPROTECT is reset after any reset".
#[test]
fn the_access_port_protection_keeps_disable_over_a_soft_reset() {
    for (cause, disable) in [(Reset::Software, 0x5A), (Reset::External, 0), (Reset::PowerOn, 0)] {
        let mut mcu = idle();
        assert_eq!([mcu.get(DISABLE), mcu.get(FORCEPROTECT)], [0, 0xFFFF_FFFF]);
        mcu.set(DISABLE, 0x5A);
        mcu.set(FORCEPROTECT, 0);
        assert_eq!([mcu.get(DISABLE), mcu.get(FORCEPROTECT)], [0x5A, 0]);
        mcu.reset(cause).unwrap();
        assert_eq!([mcu.get(DISABLE), mcu.get(FORCEPROTECT)], [disable, 0xFFFF_FFFF]);
    }
}

/// Sections 5.3.7.18 and 5.3.7.19.
#[test]
fn the_dcdc_converters_can_be_enabled() {
    let mut mcu = idle();
    mcu.set(DCDCEN, 1);
    assert_eq!([mcu.get(DCDCEN), mcu.get(DCDCEN0)], [1, 0]);
    mcu.set(DCDCEN0, 1);
    mcu.set(DCDCEN, 0);
    assert_eq!([mcu.get(DCDCEN), mcu.get(DCDCEN0)], [0, 1]);
}

/// Section 5.3.7.12: RAMSTATUS has a bit for each of four blocks. Section
/// 5.3.7.21: every section has power after reset. Section 4.2: RAM8 has six
/// sections.
#[test]
fn the_ram_has_power_and_keeps_it() {
    let mut mcu = idle();
    assert_eq!([mcu.get(POWER + 0x428), mcu.get(ram(8))], [0xF, 0xFFFF]);
    mcu.set(ram(8), 0x003F_003F);
    assert_eq!(mcu.get(ram(8)), 0x003F_003F);
    for block in [0, 8] {
        let text = idle().try_set(ram(block) + 8, 1).unwrap_err().to_string();
        assert!(text.contains("a section of the RAM without power is not modelled"), "{text}");
    }
}

#[test]
fn what_power_has_no_model_for_is_a_fault() {
    for (register, value, what) in [
        (POWER + 0x500, 1, "SYSTEMOFF"),
        (POFCON, 0x19, "the power-fail comparator"),
        (POWER + 0x304, 1 << 7, "the interrupt of an event without a model"),
    ] {
        let text = idle().try_set(register, value).unwrap_err().to_string();
        assert!(text.contains(what), "{text}");
    }
    let text = idle().try_get(POWER + 0x438).unwrap_err().to_string();
    assert!(text.contains("USBREGSTATUS is not modelled yet"), "{text}");
}
