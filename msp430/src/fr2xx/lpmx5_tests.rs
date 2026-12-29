//! LPM3.5 and LPM4.5 of the MSP430FR2433, at its pins. SLAU445I sections
//! 1.4.3 and 8.3.3.
//!
//! The programs stop the watchdog, and read PMMIFG at 012Ah into R12 and
//! SYSRSTIV at 015Eh into R10. After power-on, which SYSRSTIV gives as 02h,
//! they set up the pins and enter the mode: PMMCTL0's password at 0121h,
//! PMMREGOFF, bit 4 of 0120h, and LPM4's bits in SR, F0h. After any other
//! reset they take the path `woken`, which drives P1.0 high and clears
//! LOCKLPM5, bit 0 of PM5CTL0 at 0130h, so that P1.0 rises as the chip runs
//! again. P1's registers are P1OUT at 0202h, P1DIR at 0204h, P1REN at 0206h,
//! P1IES at 0218h, P1IE at 021Ah and P1IFG at 021Ch, SLASE59F table 6-33. The
//! RTC's are RTCCTL at 0300h and RTCMOD at 0308h, and the backup memory starts
//! at 0660h. The chip enters the mode in its first 100 µs.

use microsim_asm::msp430_asm;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, named, of_u1, r};

/// The time at which the tests' wake-up event comes.
const EVENT_US: u64 = 1000;

/// The chip with `elf` loaded.
fn chip(elf: &[u8]) -> Standalone {
    load(config(), elf)
}

/// Run `mcu` until `us` µs after power-on.
fn run_to(mcu: &mut Standalone, us: u64) {
    mcu.run_until(Time::from_us(us)).unwrap();
}

/// The fault that `mcu` stops with by `us` µs after power-on.
fn fault_by(mcu: &mut Standalone, us: u64) -> ComponentFault {
    of_u1(mcu.run_until(Time::from_us(us)).unwrap_err())
}

/// A driver on the chip's pin `name`, as something on the board.
fn driver(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

/// The level of the chip's pin `name`.
fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

/// When P1.0 first went high, if it has.
fn rose(mcu: &Standalone) -> Option<Time> {
    let history = mcu.nets().history(mcu.pad("P1.0").unwrap());
    history.iter().find(|&&(_, level)| level == Level::High).map(|&(time, _)| time)
}

/// The chip running `elf`, which arms P1.3 to wake it, with a driver on
/// P1.3 that pulls it low at [`EVENT_US`].
fn woken_by_p1_3(elf: &[u8]) -> Standalone {
    let mut mcu = chip(elf);
    let pin = driver(&mut mcu, "P1.3");
    mcu.driver_schedule(pin, Drive::Low, Time::from_us(EVENT_US));
    mcu
}

/// The program that enters LPM4.5 with P1.0 an output driving low and P1.3
/// an input with its pullup, its falling edge armed to wake the chip, and
/// once woken reads P1IFG into R11.
fn lpm4_5_on_p1_3() -> &'static [u8] {
    msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x012a, r12
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x01, &0x0204
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov.b &0x021c, r11
         mov.b #0x09, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         jmp ."
    )
}

// ---- LPM4.5 ----

/// "A wake-up event on an I/O, if configured and enabled. The interrupt
/// flag of the corresponding port pin is set (PxIFG). The PMMLPM5IFG bit is
/// set", and "Any exit from LPMx.5 causes a BOR", SLAU445I section 1.4.3.2.
/// SYSRSTIV gives it as 08h, "LPMx.5 wakeup (BOR)", SLASE59F table 6-9, and
/// PMMLPM5IFG is PMMIFG's bit 15, SLAU445I section 2.3.5.
#[test]
fn an_armed_pin_s_edge_wakes_the_chip_from_lpm4_5_with_sysrstiv_08h_and_its_pxifg_set() {
    let mut mcu = woken_by_p1_3(lpm4_5_on_p1_3());
    run_to(&mut mcu, EVENT_US + 1000);
    assert_eq!([10, 11, 12].map(|n| r(&mcu, n)), [0x08, 0x08, 0x8000]);
    assert_eq!(level(&mcu, "P1.0"), Level::High);
}

/// tWAKE-UP LPM4.5 is 350 µs with SVSHE = 1, as after a BOR, "measured from
/// the edge of an external wake-up signal ... until the first instruction of
/// the user program is executed", SLASE59F table 5-3 and its note 2.
#[test]
fn the_chip_wakes_from_lpm4_5_350_us_after_the_edge_with_svshe_set() {
    let mut mcu = woken_by_p1_3(lpm4_5_on_p1_3());
    run_to(&mut mcu, EVENT_US + 350);
    assert_eq!(level(&mcu, "P1.0"), Level::Low);
    run_to(&mut mcu, EVENT_US + 1000);
    let rose = rose(&mcu).unwrap();
    let after = (rose - Time::from_us(EVENT_US + 350)).as_ps();
    assert!(after > 0 && after < 30_000_000, "{rose:?}");
}

/// tWAKE-UP LPM4.5 is 1 ms with SVSHE = 0, SLASE59F table 5-3: "In LPM4.5,
/// enabling the SVS also results in approximately 10 times faster start-up
/// time", SLAU445I section 2.2.4.
#[test]
fn the_chip_wakes_from_lpm4_5_1_ms_after_the_edge_with_svshe_clear() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x01, &0x0204
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         bic.b #0x40, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov.b #0x09, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US + 1000);
    assert_eq!(level(&mcu, "P1.0"), Level::Low);
    run_to(&mut mcu, EVENT_US + 2000);
    let rose = rose(&mcu).unwrap();
    let after = (rose - Time::from_us(EVENT_US + 1000)).as_ps();
    assert!(after > 0 && after < 30_000_000, "{rose:?}");
}

/// "During LPMx.5 the I/O pin states are held and locked based on the
/// settings before LPMx.5 entry", and after it "the I/O pins remain locked
/// while LOCKLPM5 remains set ... Any changes to the port configuration
/// registers while LOCKLPM5 is set have no effect on the I/O pins", SLAU445I
/// section 8.3.3. Here P1.0 drives low and P1.1 high into LPM4.5, and once
/// woken the program sets P1OUT the other way round, waits and clears
/// LOCKLPM5.
#[test]
fn the_pins_stay_as_they_entered_lpm4_5_until_locklpm5_is_cleared() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x0a, &0x0202
         mov.b #0x03, &0x0204
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov.b #0x01, &0x0202
         mov.b #0x03, &0x0204
         mov #200, r4
     wait:
         dec r4
         jnz wait
         bic #1, &0x0130
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US - 100);
    assert_eq!([level(&mcu, "P1.0"), level(&mcu, "P1.1")], [Level::Low, Level::High]);
    run_to(&mut mcu, EVENT_US + 400);
    assert_eq!([level(&mcu, "P1.0"), level(&mcu, "P1.1")], [Level::Low, Level::High]);
    run_to(&mut mcu, EVENT_US + 2000);
    assert_eq!([level(&mcu, "P1.0"), level(&mcu, "P1.1")], [Level::High, Level::Low]);
}

/// "Note that the PxIFG flag cannot be cleared until the LOCKLPM5 bit has
/// been cleared", SLAU445I section 8.3.3. Once woken, the program clears
/// P1IFG and reads it into R11, then clears LOCKLPM5 and does the same into
/// R13.
#[test]
fn pxifg_stays_set_until_locklpm5_is_cleared() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov.b #0, &0x021c
         mov.b &0x021c, r11
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b &0x021c, r13
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US + 1000);
    assert_eq!([10, 11, 13].map(|n| r(&mcu, n)), [0x08, 0x08, 0x00]);
}

/// PxIV gives the flag while LOCKLPM5 is set, but does not clear it, as
/// "the PxIFG flag cannot be cleared until the LOCKLPM5 bit has been
/// cleared", SLAU445I section 8.3.3. Once woken, the program enables P1.3's
/// interrupt and reads P1IV, at 020Eh, into R11 and R13, then clears
/// LOCKLPM5 and reads it into R14 and R15.
#[test]
fn pxiv_does_not_clear_the_flag_until_locklpm5_is_cleared() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov.b #0x08, &0x021a
         mov &0x020e, r11
         mov &0x020e, r13
         bic #1, &0x0130
         mov &0x020e, r14
         mov &0x020e, r15
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US + 1000);
    assert_eq!([11, 13, 14, 15].map(|n| r(&mcu, n)), [0x08, 0x08, 0x08, 0x00]);
}

/// A pin armed to wake the chip whose PxIES nothing has written would wake
/// it on an edge that nobody knows, as PxIES is undefined after a reset,
/// SLAU445I table 8-16. P1.3 is pulled up.
#[test]
fn a_pin_armed_without_pxies_written_as_the_chip_enters_lpmx_5_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0x08, &0x0202
         mov.b #0x08, &0x0206
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp ."
    ));
    let what = "a pin armed to wake the chip from LPM3.5 or LPM4.5 whose PxIES nothing has written";
    assert_eq!(fault_by(&mut mcu, 1000), named("P1", PeripheralFault::Undefined { what }));
}

/// "It is not possible to wake up from a port interrupt if its respective
/// port interrupt flag is already asserted", SLAU445I section 8.3.3. Here
/// P1IFG.3 is set as the chip enters LPM4.5.
#[test]
fn an_edge_at_a_pin_whose_flag_is_set_does_not_wake_the_chip() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x01, &0x0204
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0x08, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov.b #0x09, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US + 3000);
    assert_eq!(rose(&mcu), None);
}

/// "Setting the PxIES bit of the corresponding register determines the
/// edge transition that wakes the device", SLAU445I section 8.3.3. Here
/// P1IES.3 is clear, so the rising edge wakes the chip, and the falling one
/// before it does not.
#[test]
fn only_the_edge_that_pxies_selects_wakes_the_chip() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x01, &0x0204
         mov.b #0x08, &0x0206
         mov.b #0x00, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov.b #0x09, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         jmp ."
    ));
    let pin = driver(&mut mcu, "P1.3");
    mcu.driver_schedule(pin, Drive::Low, Time::from_us(EVENT_US));
    mcu.driver_schedule(pin, Drive::HighZ, Time::from_us(2 * EVENT_US));
    run_to(&mut mcu, 2 * EVENT_US + 1000);
    let rose = rose(&mcu).unwrap();
    assert!(rose > Time::from_us(2 * EVENT_US + 350), "{rose:?}");
    assert_eq!(r(&mcu, 10), 0x08);
}

/// "A wake-up signal from the RST pin", SLAU445I section 1.4.3.2: "Pulling
/// the reset pin during the LPM4.5 low-power reset state causes the device to
/// enter its default reset state", section 2.2.5, which SYSRSTIV gives as
/// 04h, SLASE59F table 6-9. The chip runs tWAKE-UP-RESET after the pin rises,
/// table 5-3.
#[test]
fn rst_low_in_lpm4_5_resets_the_chip_with_sysrstiv_04h() {
    let mut mcu = chip(lpm4_5_on_p1_3());
    let rst = driver(&mut mcu, "RST");
    mcu.driver_schedule(rst, Drive::Low, Time::from_us(EVENT_US));
    mcu.driver_schedule(rst, Drive::HighZ, Time::from_us(EVENT_US + 10));
    run_to(&mut mcu, EVENT_US + 900);
    assert_eq!(rose(&mcu), None);
    run_to(&mut mcu, EVENT_US + 1200);
    assert_eq!([10, 12].map(|n| r(&mcu, n)), [0x04, 0x0200]);
    assert_eq!(level(&mcu, "P1.0"), Level::High);
}

/// "The SRAM content is lost", SLAU445I section 1.4.3: a read of RAM that
/// the program wrote before LPM4.5 is one of RAM that nothing has written.
#[test]
fn the_ram_loses_what_it_holds_in_lpm4_5() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov #0x1234, &0x2000
         mov.b #0x08, &0x0202
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov &0x2000, r11
         jmp ."
    ));
    let ComponentFault::Finding { kind, .. } = fault_by(&mut mcu, EVENT_US + 1000) else {
        panic!("no finding")
    };
    assert_eq!(kind, FindingKind::UnwrittenMemory);
}

/// SLASE59F table 6-1 has the backup memory off in LPM4.5: a read of a word
/// that the program wrote before is one of a word that nothing has written.
/// SLAU445I section 7.1.
#[test]
fn the_backup_memory_loses_what_it_holds_in_lpm4_5() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov #0x1234, &0x0660
         mov.b #0x08, &0x0202
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov &0x0660, r11
         jmp ."
    ));
    let what = "a read of backup memory that nothing has written since power-on";
    let fault = fault_by(&mut mcu, EVENT_US + 1000);
    assert_eq!(fault, named("BAKMEM", PeripheralFault::Undefined { what }));
}

/// "In LPM4.5 the RTC LDO and the connected modules are switched off",
/// SLAU445I section 1.4.3: RTCMOD reads BEEFh after LPM4.5, its value after a
/// brownout, table 15-4.
#[test]
fn lpm4_5_resets_the_rtc_s_registers() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov #0x1234, &0x0308
         mov.b #0x08, &0x0202
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov &0x0308, r11
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US + 1000);
    assert_eq!([10, 11].map(|n| r(&mcu, n)), [0x08, 0xBEEF]);
}

// ---- LPM3.5 ----

/// The program that has the RTC count the VLO from RTCSR with RTCMOD = 9 and
/// RTCIE set, and enters LPM3.5 with P1.0 an output driving low and 1234h in
/// the backup memory. Once woken it reads RTCCTL into R11 and the backup
/// memory into R13, and once it has cleared LOCKLPM5 writes 5 to RTCMOD and
/// reads it back into R14.
fn lpm3_5_on_the_rtc() -> &'static [u8] {
    msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x012a, r12
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov #0x1234, &0x0660
         mov.b #0x00, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         mov #9, &0x0308
         mov #0x3042, &0x0300
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov &0x0300, r11
         mov &0x0660, r13
         mov.b #0x01, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         mov #5, &0x0308
         mov &0x0308, r14
         jmp ."
    )
}

/// "The device enters LPM3.5 if any module that is connected to the RTC LDO
/// is enabled", SLAU445I section 1.4.3.1, and "A wake-up event from the RTC,
/// if enabled. The corresponding interrupt flag in the RTC is set. The
/// PMMLPM5IFG bit is set", section 1.4.3.2. The RTC counts the VLO in LPM3.5,
/// SLASE59F table 6-1, and keeps its registers, so RTCCTL reads 3003h, RTCSS,
/// RTCIE and RTCIFG. The VLO's 10 kHz overflow the counter 1 ms after RTCSR,
/// and the chip runs tWAKE-UP LPM3.5, 350 µs, later, table 5-3.
#[test]
fn an_rtc_overflow_wakes_the_chip_from_lpm3_5_350_us_later() {
    let mut mcu = chip(lpm3_5_on_the_rtc());
    run_to(&mut mcu, 1350);
    assert_eq!(rose(&mcu), None);
    run_to(&mut mcu, 2000);
    assert_eq!([10, 11, 12].map(|n| r(&mcu, n)), [0x08, 0x3003, 0x8000]);
    let rose = rose(&mcu).unwrap();
    assert!(rose < Time::from_us(1400), "{rose:?}");
}

/// The RTC wakes the chip "if enabled", SLAU445I section 1.4.3.2: without
/// RTCIE its overflows do not. RTCCTL 3040h selects the VLO with RTCSR.
#[test]
fn an_rtc_overflow_without_rtcie_does_not_wake_the_chip_from_lpm3_5() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x00, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         mov #9, &0x0308
         mov #0x3040, &0x0300
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov.b #0x01, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         jmp ."
    ));
    run_to(&mut mcu, 5000);
    assert_eq!(rose(&mcu), None);
}

/// SLASE59F table 6-1 has the backup memory on in LPM3.5, and SLAU445I
/// section 7.1 has it work "from AM to LPM3.5".
#[test]
fn the_backup_memory_keeps_what_it_holds_in_lpm3_5() {
    let mut mcu = chip(lpm3_5_on_the_rtc());
    run_to(&mut mcu, 2000);
    assert_eq!([10, 13].map(|n| r(&mcu, n)), [0x08, 0x1234]);
}

/// After LPMx.5 "the state of the I/Os and the modules connected to the RTC
/// LDO are locked and remain unchanged until you clear the LOCKLPM5 bit",
/// SLAU445I section 1.4.3.2, which does not say what a write to the RTC then
/// does: it faults.
#[test]
fn a_write_to_the_rtc_before_locklpm5_is_cleared_after_lpm3_5_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         bic #1, &0x0130
         mov #9, &0x0308
         mov #0x3042, &0x0300
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov #0x3040, &0x0300
         jmp ."
    ));
    let what = "a write to the RTC, or a read of RTCIV, while LOCKLPM5 holds it after LPM3.5, \
                which SLAU445I section 1.4.3.2 says \"remain[s] unchanged\"";
    assert_eq!(fault_by(&mut mcu, 2000), named("RTC", PeripheralFault::Undefined { what }));
}

/// Once LOCKLPM5 is cleared, the RTC's registers are firmware's again.
#[test]
fn the_rtc_takes_writes_once_locklpm5_is_cleared_after_lpm3_5() {
    let mut mcu = chip(lpm3_5_on_the_rtc());
    run_to(&mut mcu, 2000);
    assert_eq!([10, 14].map(|n| r(&mcu, n)), [0x08, 5]);
}

/// SLASE59F table 6-1 has SMCLK off in LPM3.5, while the RTC that counts it
/// makes the mode LPM3.5, SLAU445I section 1.4.3.1. RTCCTL 1042h selects
/// SMCLK with RTCSR and RTCIE, and RTCMOD FFFFh keeps the first overflow far
/// off.
#[test]
fn lpm3_5_with_the_rtc_counting_smclk_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0xffff, &0x0308
         mov #0x1042, &0x0300
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp ."
    ));
    let what = "LPM3.5 while the RTC counts SMCLK, which SLASE59F table 6-1 has off in LPM3.5";
    assert_eq!(fault_by(&mut mcu, 1000), named("RTC", PeripheralFault::Undefined { what }));
}

/// Neither SLAU445I section 1.4.3.2 nor SLASE59F says whether RTCIFG that is
/// set as the chip enters LPM3.5 wakes it. Here the program waits for the
/// first overflow, 1 ms after RTCSR, with GIE clear.
#[test]
fn lpm3_5_with_the_rtc_s_interrupt_pending_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #9, &0x0308
         mov #0x3042, &0x0300
     wait:
         bit #1, &0x0300
         jz wait
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp ."
    ));
    let what = "LPM3.5 while RTCIFG requests the RTC's interrupt, which the documents do not say \
                wakes the chip or not";
    assert_eq!(fault_by(&mut mcu, 2000), named("RTC", PeripheralFault::Undefined { what }));
}

// ---- after the wake-up ----

/// LOCKLPM5 is `-[1]`, figure 2-9: a PUC keeps it, and with it the pins as
/// LPM4.5 left them, SLAU445I section 8.3.3. Once woken the program causes a
/// PUC with a wrong password to WDTCTL, which SYSRSTIV gives as 18h,
/// SLASE59F table 6-9. After it, it sets P1.0 high in P1OUT and waits, with
/// LOCKLPM5 still set.
#[test]
fn the_pins_stay_held_through_a_puc_after_lpm4_5() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x01, &0x0204
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         cmp #0x08, r10
         jne puc
         mov #0, &0x01cc
     puc:
         mov.b #0x09, &0x0202
         mov.b #0x01, &0x0204
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US + 1000);
    assert_eq!(r(&mcu, 10), 0x18);
    assert_eq!(level(&mcu, "P1.0"), Level::Low);
}

/// A BOR other than the wake-up leaves the pins high-impedance until LOCKLPM5
/// is cleared, SLAU445I section 8.3.1. Once woken the program sets PMMSWBOR,
/// bit 2 of PMMCTL0, whose BOR SYSRSTIV gives as 06h, SLASE59F table 6-9.
#[test]
fn a_bor_after_lpm4_5_lets_the_held_pins_go_high_impedance() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x01, &0x0204
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         cmp #0x08, r10
         jne bor
         mov.b #0xa5, &0x0121
         bis.b #0x04, &0x0120
     bor:
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US + 3000);
    assert_eq!(r(&mcu, 10), 0x06);
    assert_eq!(level(&mcu, "P1.0"), Level::Floating);
}

// ---- entry ----

/// "If the WDT is enabled and in watchdog mode, the device does not enter
/// LPMx.5", SLAU445I section 1.4.3.1, which does not say what it does
/// instead.
#[test]
fn lpmx_5_with_the_watchdog_in_watchdog_mode_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp ."
    ));
    let what = "LPM3.5 or LPM4.5 with the watchdog in watchdog mode, which SLAU445I section \
                1.4.3.1 says the chip does not enter, without saying what it does";
    assert_eq!(fault_by(&mut mcu, 1000), named("WDT", PeripheralFault::Undefined { what }));
}

/// Only the watchdog in watchdog mode keeps the chip from LPMx.5, SLAU445I
/// section 1.4.3.1: in interval timer mode, WDTCTL 5A1Ch with WDTCNTCL and
/// the interval after a PUC, it enters LPM4.5, and P1.3 wakes it.
#[test]
fn the_watchdog_in_interval_timer_mode_lets_the_chip_enter_lpmx_5() {
    let mut mcu = woken_by_p1_3(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a1c, &0x01cc
         mov &0x015e, r10
         cmp #0x02, r10
         jne woken
         mov.b #0x08, &0x0202
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0, &0x021c
         mov.b #0x08, &0x021a
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp .
     woken:
         mov #0x5a80, &0x01cc
         jmp ."
    ));
    run_to(&mut mcu, EVENT_US + 1000);
    assert_eq!(r(&mcu, 10), 0x08);
}

/// SLAU445I table 1-2 has LPM3.5 and LPM4.5 entered with all of LPM4's bits,
/// and gives LPM3's with PMMREGOFF set no mode.
#[test]
fn lpm3_with_pmmregoff_set_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xd0, sr
         jmp ."
    ));
    let what = "LPM3 with PMMREGOFF set, which SLAU445I table 1-2 gives no mode";
    assert_eq!(fault_by(&mut mcu, 1000), named("PMM", PeripheralFault::Undefined { what }));
}

/// "Before entering LPMx.5 ... Set all I/Os to general-purpose I/Os",
/// SLAU445I section 8.3.3. Here SYSCFG2's ADCPCTL0, at 0164h, makes P1.0 the
/// ADC's A0.
#[test]
fn a_pin_that_is_analog_as_the_chip_enters_lpmx_5_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         mov #0x0001, &0x0164
         mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         mov.b #0, &0x0121
         bis #0xf0, sr
         jmp ."
    ));
    let what = "a pin given to a peripheral's function, or analog, as the chip enters LPM3.5 or \
                LPM4.5, which SLAU445I section 8.3.3 has firmware give the port";
    assert_eq!(fault_by(&mut mcu, 1000), named("P1", PeripheralFault::Undefined { what }));
}
