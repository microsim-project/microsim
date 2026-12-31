//! POWER, APPROTECT and reset. 4413_417 v1.11 sections 5.3 and 4.8.2.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level, SourceId};
use microsim_core::units::Voltage;
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, chip, crystal_place, idle, level, program, run, wait, word};

const POWER: u32 = 0x4000_0000;
const HFCLKSTART: u32 = POWER;
const POFWARN: u32 = POWER + 0x108;
const SLEEPENTER: u32 = POWER + 0x114;
const SLEEPEXIT: u32 = POWER + 0x118;
const USBDETECTED: u32 = POWER + 0x11C;
const USBREMOVED: u32 = POWER + 0x120;
const INTENSET: u32 = POWER + 0x304;
const SYSTEMOFF: u32 = POWER + 0x500;
const P0: u32 = 0x5000_0000;
const RESETREAS: u32 = POWER + 0x400;
const USBREGSTATUS: u32 = POWER + 0x438;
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
    let text = idle().try_set(INTENSET, 1 << 9).unwrap_err().to_string();
    assert!(text.contains("the interrupt of an event without a model"), "{text}");
}

/// Wakes from two WFIs with interrupts masked, 100 µs apart by TIMER4.
const SLEEPS: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0x4001B000
        movs r1, #1
        movs r2, #100
        str r2, [r0, #0x540] @ CC[0]
        str r1, [r0, #0x200] @ SHORTS: COMPARE0_CLEAR
        movs r2, #1 << 16
        str r2, [r0, #0x304] @ INTENSET: COMPARE[0]
        ldr r2, =0xE000E100
        movs r3, #1 << 27
        str r3, [r2]
        str r1, [r0] @ START
        wfi
        b .
    "
);

/// Sections 5.3.7.4 and 5.3.7.5: "CPU entered WFI/WFE sleep" and "CPU exited
/// WFI/WFE sleep".
#[test]
fn the_events_tell_when_the_core_sleeps() {
    let mut mcu = chip();
    mcu.load(&elf_parse(SLEEPS, EM_ARM).unwrap()).unwrap();
    let events = |mcu: &mut Standalone| [SLEEPENTER, SLEEPEXIT].map(|event| mcu.get(event));
    assert_eq!(events(&mut mcu), [0, 0]);
    mcu.advance_to(Time::from_us(50)).unwrap();
    assert_eq!(events(&mut mcu), [1, 0]);
    mcu.advance_to(Time::from_us(99)).unwrap();
    assert_eq!(events(&mut mcu), [1, 0]);
    mcu.advance_to(Time::from_us(105)).unwrap();
    assert_eq!(events(&mut mcu), [1, 1]);
}

/// SLEEPENTER has bit 5 of INTENSET, and SLEEPEXIT bit 6. The PPI hears of them
/// as of any event.
#[test]
fn the_events_of_the_sleep_reach_the_ppi() {
    const EGU0: u32 = 0x4001_4000;
    let mut mcu = chip();
    mcu.load(&elf_parse(SLEEPS, EM_ARM).unwrap()).unwrap();
    for (n, event) in [(0, SLEEPENTER), (1, SLEEPEXIT)] {
        mcu.set(0x4001_F510 + 8 * n, event);
        mcu.set(0x4001_F514 + 8 * n, EGU0 + 4 * n);
    }
    mcu.set(0x4001_F504, 0b11);
    mcu.advance_to(Time::from_us(50)).unwrap();
    assert_eq!([mcu.get(EGU0 + 0x100), mcu.get(EGU0 + 0x104)], [1, 0]);
    mcu.advance_to(Time::from_us(105)).unwrap();
    assert_eq!([mcu.get(EGU0 + 0x100), mcu.get(EGU0 + 0x104)], [1, 1]);
}

/// A chip whose core never sleeps, on 3.3 V.
fn busy() -> Standalone {
    let mut mcu = chip();
    let data = [0x2004_0000_u32, 9, 0xE7FE_E7FE].iter().flat_map(|w| w.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0, data }]).unwrap();
    supply(&mut mcu, 3300);
    mcu.run(16).unwrap();
    mcu
}

/// Put VDD at `mv`.
fn supply(mcu: &mut Standalone, mv: i64) {
    mcu.volts_set(Voltage::from_mv(mv));
}

/// Whether POFWARN came since the last time.
fn warned(mcu: &mut Standalone) -> bool {
    wait(mcu, Time::from_us(1));
    let warned = mcu.get(POFWARN) == 1;
    mcu.set(POFWARN, 0);
    warned
}

/// POFCON with POF and THRESHOLD.
const fn threshold(threshold: u32) -> u32 {
    1 | threshold << 1
}

/// Section 5.3.7.15: THRESHOLD from 4, V17, to 15, V28. Section 5.3.1.6: "When
/// the supply voltage falls below the defined threshold, the power-fail
/// comparator generates an event".
#[test]
fn a_supply_below_the_threshold_gives_pofwarn() {
    for (value, mv) in [(5, 1800), (9, 2200), (15, 2800)] {
        let mut mcu = busy();
        mcu.set(POFCON, threshold(value));
        supply(&mut mcu, mv + 10);
        assert!(!warned(&mut mcu), "{mv}");
        supply(&mut mcu, mv - 10);
        assert!(warned(&mut mcu), "{mv}");
        // Once.
        assert!(!warned(&mut mcu), "{mv}");
    }
}

/// Section 5.3.8.4: VPOFHYST is 50 mV. "The comparator features a hysteresis",
/// and warns again only after the supply rose above it.
#[test]
fn the_comparator_has_a_hysteresis() {
    let mut mcu = busy();
    mcu.set(POFCON, threshold(15));
    for (mv, warns) in
        [(2790, true), (2840, false), (2790, false), (2860, false), (2810, false), (2790, true)]
    {
        supply(&mut mcu, mv);
        assert_eq!(warned(&mut mcu), warns, "{mv}");
    }
}

/// "This event is also generated when the supply voltage is already below the
/// threshold at the time the power-fail comparator is enabled, or if the
/// threshold is re-configured to a level above the supply voltage."
#[test]
fn enabling_the_comparator_below_the_threshold_gives_pofwarn() {
    let mut mcu = busy();
    supply(&mut mcu, 2500);
    assert!(!warned(&mut mcu));
    mcu.set(POFCON, threshold(15));
    assert!(warned(&mut mcu));
    mcu.set(POFCON, threshold(10));
    assert!(!warned(&mut mcu));
    mcu.set(POFCON, threshold(14));
    assert!(warned(&mut mcu));
    mcu.set(POFCON, 0);
    supply(&mut mcu, 2000);
    assert!(!warned(&mut mcu));
}

/// "the power-fail comparator is not active in System OFF or System ON when
/// HFCLK is not running", which it is with the HFXO started. "Values 0-3 set
/// threshold below 1.7 V and should not be used".
#[test]
fn what_the_comparator_does_is_a_fault_if_unknown() {
    for hfxo in [false, true] {
        let mut mcu = idle();
        crystal_place(&mut mcu, ["XC1", "XC2"], 32_000_000, None);
        supply(&mut mcu, 3300);
        mcu.set(POFCON, threshold(15));
        if hfxo {
            mcu.set(HFCLKSTART, 1);
            wait(&mut mcu, Time::from_ms(1));
        }
        supply(&mut mcu, 2700);
        let end = mcu.now() + Time::from_us(1);
        match mcu.advance_to(end) {
            Ok(_) => assert!(hfxo && mcu.get(POFWARN) == 1),
            Err(fault) => {
                let text = fault.to_string();
                assert!(!hfxo && text.contains("while the core sleeps"), "{text}");
            }
        }
    }
    let text = busy().try_set(POFCON, threshold(3)).unwrap_err().to_string();
    assert!(text.contains("below that for 1.7 V"), "{text}");
}

/// Goes into System OFF after power-on, with the first section of the RAM
/// retained, P0.13 high, and P0.11 pulled up and sensed for a low level. After
/// a wake-up it stores RESETREAS and GPREGRET after what it stored before.
const GOES_OFF: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r0, =0x40000000
        ldr r1, =0x20000000
        ldr r2, [r0, #0x400] @ RESETREAS
        cbnz r2, woken
        ldr r2, =0x600D
        str r2, [r1]
        ldr r3, =0x20001000
        str r2, [r3]
        movs r2, #0x57
        str r2, [r0, #0x51C] @ GPREGRET
        movs r2, #1 << 16
        str r2, [r0, #0x904] @ RAM[0].POWERSET: S0RETENTION
        ldr r3, =0x50000000
        ldr r2, =0x3000C
        str r2, [r3, #0x72C] @ PIN_CNF[11]
        movs r2, #1 << 13
        str r2, [r3, #0x518] @ DIRSET
        str r2, [r3, #0x508] @ OUTSET
        dsb
        movs r2, #1
        str r2, [r0, #0x500] @ SYSTEMOFF
        udf #0
    woken:
        str r2, [r1, #4]
        ldr r2, [r0, #0x51C]
        str r2, [r1, #8]
        b .
    "
);

/// A chip with [`GOES_OFF`] that went into System OFF, and a driver on P0.11.
fn off() -> (Standalone, DriverId) {
    let mut mcu = chip();
    mcu.load(&elf_parse(GOES_OFF, EM_ARM).unwrap()).unwrap();
    let button = bench(&mut mcu, "P0.11");
    wait(&mut mcu, Time::from_us(50));
    assert!(mcu.chip.held_in_reset());
    (mcu, button)
}

/// Section 5.3.3: "The system is reset when it wakes up from System OFF mode",
/// for "The DETECT signal". Section 5.3.7.11: OFF is bit 16 of RESETREAS.
/// Section 5.3.8.3: tOFF2ON is 16.5 µs. The retained registers and a retained
/// section of the RAM keep what they have (sections 5.3.5 and 5.3.6.8).
#[test]
fn a_pin_wakes_the_chip_from_system_off() {
    let (mut mcu, button) = off();
    wait(&mut mcu, Time::from_ms(100));
    assert!(mcu.chip.held_in_reset());
    let pressed = mcu.now();
    mcu.sim.drive(button, Drive::Low);
    wait(&mut mcu, Time::from_us(16));
    assert!(mcu.chip.held_in_reset());
    wait(&mut mcu, Time::from_us(10));
    let started = mcu.time_of_cycle(mcu.chip.running_since().unwrap());
    let took = started - pressed;
    assert!(took >= Time::from_ns(16_500) && took < Time::from_ns(16_600), "{took}");
    let words = [0, 4, 8].map(|offset| word(&mcu, 0x2000_0000 + offset));
    assert_eq!(words, [0x600D, 1 << 16, 0x57]);
}

/// Section 5.3.5, table 7: a section whose RETENTION is off is not retained in
/// System OFF. What it holds then the document does not say. Here it holds what
/// it did at power-on.
#[test]
fn the_ram_without_retention_is_lost() {
    let (mcu, _) = off();
    assert_eq!([word(&mcu, 0x2000_0000), word(&mcu, 0x2000_1000)], [0x600D, 0]);

    let mut mcu = idle();
    let last = 0x2003_FFFC;
    for address in [last - 0x8000, last] {
        program(&mut mcu, address, 0x600D);
    }
    mcu.set(ram(8), 0x0020_FFFF);
    mcu.set(SYSTEMOFF, 1);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!([word(&mcu, last - 0x8000), word(&mcu, last)], [0, 0x600D]);
}

/// Table of section 5.3.6.8: a wake-up from System OFF does not reset the GPIO,
/// so that the pins stay as they are over it.
#[test]
fn the_gpio_drives_its_pins_in_system_off() {
    let (mut mcu, button) = off();
    let levels = |mcu: &Standalone| mcu.nets().history(mcu.pad("P0.13").unwrap()).len();
    let before = levels(&mcu);
    assert_eq!([level(&mcu, "P0.13"), level(&mcu, "P0.11")], [Level::High; 2]);
    mcu.sim.drive(button, Drive::Low);
    wait(&mut mcu, Time::from_us(50));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!((level(&mcu, "P0.13"), levels(&mcu)), (Level::High, before));
    assert_eq!([mcu.get(P0 + 0x504), mcu.get(P0 + 0x514)], [1 << 13; 2]);
    assert_eq!([mcu.get(P0 + 0x72C), mcu.get(P0 + 0x520)], [0x3_000C, 1 << 11]);
}

/// Section 6.10.2: "Setting the system to System OFF while DETECT is high will
/// cause a wakeup from System OFF reset."
#[test]
fn a_high_detect_wakes_the_chip_at_once() {
    let mut mcu = idle();
    let button = bench(&mut mcu, "P0.11");
    mcu.sim.drive(button, Drive::Low);
    mcu.set(P0 + 0x72C, 0x3_000C);
    wait(&mut mcu, Time::from_us(1));
    mcu.set(SYSTEMOFF, 1);
    wait(&mut mcu, Time::from_us(10));
    assert!(mcu.chip.held_in_reset());
    wait(&mut mcu, Time::from_us(10));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcu.get(RESETREAS), 1 << 16);
}

/// The table of section 5.3.6.8: a pin reset resets the GPIO and the retained
/// registers too. It is one of the ways out of System OFF (section 5.3.3).
#[test]
fn a_reset_ends_system_off() {
    let mut mcu = idle();
    for register in [0x1000_1200, 0x1000_1204] {
        program(&mut mcu, register, 0x7FFF_FFD2);
    }
    let pin = bench(&mut mcu, "P0.18");
    mcu.reset(Reset::PowerOn).unwrap();
    wait(&mut mcu, Time::from_us(10));
    mcu.set(GPREGRET, 0x57);
    mcu.set(P0 + 0x518, 1 << 13);
    mcu.set(SYSTEMOFF, 1);
    wait(&mut mcu, Time::from_ms(1));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(level(&mcu, "P0.13"), Level::Low);
    mcu.sim.drive(pin, Drive::Low);
    wait(&mut mcu, Time::from_us(10));
    assert_eq!(level(&mcu, "P0.13"), Level::Floating);
    mcu.sim.drive(pin, Drive::HighZ);
    wait(&mut mcu, Time::from_us(10));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!([RESETREAS, GPREGRET, P0 + 0x514].map(|register| mcu.get(register)), [1, 0, 0]);
}

/// Section 5.3.3: "Before entering System OFF mode, all on-going EasyDMA
/// transactions need to have completed."
#[test]
fn system_off_during_a_transfer_is_a_fault() {
    const UARTE0: u32 = 0x4000_2000;
    for waits in [false, true] {
        let mut mcu = idle();
        mcu.set(P0 + 0x518, 1 << 6);
        for (register, value) in
            [(0x50C, 6), (0x500, 8), (0x544, 0x2000_0000), (0x548, 10), (0x008, 1)]
        {
            mcu.set(UARTE0 + register, value);
        }
        // 10 bytes at 250000 baud take 400 µs.
        wait(&mut mcu, Time::from_us(if waits { 500 } else { 100 }));
        mcu.set(SYSTEMOFF, 1);
        let end = mcu.now() + Time::from_us(10);
        match mcu.advance_to(end) {
            Ok(_) => assert!(waits),
            Err(fault) => {
                let text = fault.to_string();
                assert!(!waits && text.contains("System OFF during a transfer"), "{text}");
            }
        }
    }
}

/// Section 5.3.7.13: SYSTEMOFF is write-only, and 1 is Enter.
#[test]
fn systemoff_takes_only_a_one() {
    assert!(idle().try_get(SYSTEMOFF).is_err());
    assert!(idle().try_set(SYSTEMOFF, 0).is_err());
}

/// A supply on VBUS of `mv`.
fn vbus_place(mcu: &mut Standalone, mv: i64) -> SourceId {
    let (vbus, gnd) = (mcu.pad("VBUS").unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(vbus, gnd, Voltage::from_mv(mv))
}

/// Which of USBDETECTED and USBREMOVED came since the last time, and
/// USBREGSTATUS.
fn usb(mcu: &mut Standalone) -> [u32; 3] {
    wait(mcu, Time::from_us(1));
    let events = [USBDETECTED, USBREMOVED].map(|event| {
        let came = mcu.get(event);
        mcu.set(event, 0);
        came
    });
    [events[0], events[1], mcu.get(USBREGSTATUS)]
}

/// Section 5.3.8.7: a rising VBUS is reported by USBDETECTED at 4.0 V, and a
/// falling one by USBREMOVED at 3.6 V. VBUSDETECT is bit 0 of USBREGSTATUS
/// (section 5.3.7.13).
#[test]
fn the_events_tell_of_a_supply_on_vbus() {
    let mut mcu = idle();
    assert_eq!(usb(&mut mcu), [0, 0, 0]);
    let supply = vbus_place(&mut mcu, 0);
    for (mv, expected) in [
        (3990, [0, 0, 0]),
        (4010, [1, 0, 1]),
        (3610, [0, 0, 1]),
        (5000, [0, 0, 1]),
        (3590, [0, 1, 0]),
        (3990, [0, 0, 0]),
        (5000, [1, 0, 1]),
        (0, [0, 1, 0]),
    ] {
        mcu.sim.source_set(supply, Voltage::from_mv(mv));
        assert_eq!(usb(&mut mcu), expected, "{mv} mV");
    }
}

/// TinyUSB's driver for the nRF52840 looks at USBREGSTATUS as it starts: "USB
/// power may already be ready at this time -> no event generated".
#[test]
fn a_supply_on_vbus_from_before_a_reset_gives_no_event() {
    let mut mcu = idle();
    vbus_place(&mut mcu, 5000);
    assert_eq!(usb(&mut mcu), [1, 0, 1]);
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(usb(&mut mcu), [0, 0, 1]);
}

/// The events have bits 7 and 8 of INTENSET (section 5.3.7.9), and POWER has
/// interrupt 0.
#[test]
fn a_supply_on_vbus_requests_the_interrupt() {
    let mut mcu = idle();
    mcu.set(INTENSET, 1 << 7);
    assert!(!mcu.requested(0));
    let supply = vbus_place(&mut mcu, 5000);
    assert!(mcu.requested(0));
    mcu.set(USBDETECTED, 0);
    mcu.sim.source_set(supply, Voltage::from_mv(0));
    assert!(!mcu.requested(0));
    mcu.set(INTENSET, 1 << 8);
    assert!(mcu.requested(0));
}

/// Section 5.3.2: "When VBUS rises into its valid range while the device is in
/// System OFF, the device resets and transitions to System ON mode. The
/// RESETREAS register will have the VBUS bit set", which is bit 20.
#[test]
fn a_supply_on_vbus_wakes_the_chip_from_system_off() {
    let mut mcu = idle();
    let supply = vbus_place(&mut mcu, 5000);
    assert_eq!(usb(&mut mcu), [1, 0, 1]);
    mcu.set(SYSTEMOFF, 1);
    wait(&mut mcu, Time::from_ms(1));
    assert!(mcu.chip.held_in_reset());
    mcu.sim.source_set(supply, Voltage::from_mv(0));
    wait(&mut mcu, Time::from_ms(1));
    assert!(mcu.chip.held_in_reset());
    mcu.sim.source_set(supply, Voltage::from_mv(5000));
    wait(&mut mcu, Time::from_us(16));
    assert!(mcu.chip.held_in_reset());
    wait(&mut mcu, Time::from_us(1));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcu.get(RESETREAS), 1 << 20);
    assert_eq!(usb(&mut mcu), [0, 0, 1]);
}
