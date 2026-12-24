//! The WDT+ of the MSP430G2553, through firmware. SLAU144K chapter 10.
//!
//! The chip runs its first instruction at power-on, so the watchdog starts
//! at cycle 0. RAM at 0200h counts the times a program started: the tests
//! clear it from outside first.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::{ComponentFault, PeripheralFault};

use crate::chip::Standalone;
use crate::chip::tests::{chip, fault, finish, named, r, run};
use crate::sfr::{IFG1, Shared, ifg1};

/// `elf` loaded, with the count of starts at 0200h cleared.
fn counting(elf: &[u8]) -> Standalone {
    let mut mcu = chip(elf);
    mcu.write(0x0200, Size::Half, 0).unwrap();
    mcu
}

/// Run to `cycle`.
fn run_to(mcu: &mut Standalone, cycle: u64) {
    let time = mcu.time_of_cycle(cycle);
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// The times the program started.
fn starts(mcu: &Standalone) -> u8 {
    mcu.mem.peek(0x0200).unwrap()
}

fn wdtifg(mcu: &Standalone) -> bool {
    mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::WDTIFG != 0
}

/// "After a PUC condition, the WDT+ module is configured in the watchdog
/// mode with an initial 32768 cycle reset interval using the DCOCLK", and
/// "expiration of the selected time interval triggers a PUC", which sets
/// WDTIFG. SLAU144K section 10.2.2, SLAS735J table 7.
#[test]
fn the_watchdog_resets_the_chip_32768_cycles_after_it_starts() {
    let mut mcu = counting(msp430_asm!("inc &0x0200\n jmp ."));
    run_to(&mut mcu, 32767);
    assert_eq!((starts(&mcu), wdtifg(&mcu)), (1, false));
    run_to(&mut mcu, 32800);
    assert_eq!((starts(&mcu), wdtifg(&mcu)), (2, true));
    run_to(&mut mcu, 2 * 32768 + 32);
    assert_eq!(starts(&mcu), 3);
}

/// "Stop the watchdog: MOV #WDTPW+WDTHOLD,&WDTCTL". "Any read of WDTCTL
/// reads 069h in the upper byte." SLAU144K sections 10.2 and 10.2.7.
#[test]
fn stopping_the_watchdog_keeps_it_from_resetting_the_chip() {
    let mut mcu = counting(msp430_asm!(
        "mov #0x5a80, &0x0120
         inc &0x0200
         mov &0x0120, r5
         jmp ."
    ));
    run_to(&mut mcu, 200_000);
    assert_eq!((starts(&mcu), r(&mcu, 5)), (1, 0x6980));
}

/// "Periodically clear an active watchdog: MOV #WDTPW+WDTCNTCL,&WDTCTL",
/// which reads as 0. SLAU144K sections 10.2.7 and 10.3.1.
#[test]
fn clearing_the_counter_in_time_keeps_the_watchdog_from_resetting_the_chip() {
    let mut mcu = counting(msp430_asm!(
        "inc &0x0200
         loop: mov #0x5a08, &0x0120
         mov &0x0120, r5
         mov #3000, r4
         wait: dec r4
         jnz wait
         jmp loop"
    ));
    run_to(&mut mcu, 300_000);
    assert_eq!((starts(&mcu), r(&mcu, 5)), (1, 0x6900));
}

/// "Any write to WDTCTL with any value other than 05Ah in the upper byte is
/// a security key violation and triggers a PUC system reset regardless of
/// timer mode", and sets WDTIFG. SLAU144K section 10.2, SLAS735J table 7.
#[test]
fn a_write_without_the_password_resets_the_chip() {
    let mut mcu = counting(msp430_asm!(
        "inc &0x0200
         cmp #1, &0x0200
         jne done
         mov #0x5a80, &0x0120
         mov #0x1280, &0x0120
         done: jmp ."
    ));
    finish(&mut mcu);
    assert_eq!((starts(&mcu), wdtifg(&mcu)), (2, true));
}

/// "Any read or write access must use word instructions". SLAU144K section
/// 10.2.
#[test]
fn a_byte_access_to_wdtctl_faults() {
    let undefined = |fault| match fault {
        ComponentFault::Peripheral { peripheral, fault: PeripheralFault::Undefined { what } } => {
            peripheral == "WDT" && what.starts_with("a byte access to WDTCTL")
        }
        _ => false,
    };
    assert!(undefined(fault(msp430_asm!("mov.b &0x0120, r5\n jmp ."))));
    assert!(undefined(fault(msp430_asm!("mov.b #0x80, &0x0120\n jmp ."))));
}

/// In interval timer mode "the WDTIFG flag is set at the expiration of the
/// selected time interval", and with WDTIE and GIE set it requests the
/// interrupt at 0FFF4h, vector 26. The flag "is automatically reset when its
/// interrupt request is serviced". With WDTISx 11b the interval is 64
/// cycles of SMCLK. SLAU144K sections 10.2.3 and 10.3.1, SLAS735J table 5.
#[test]
fn interval_mode_requests_its_interrupt_each_interval() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x0400, sp
         clr r15
         mov #0x5a1b, &0x0120
         bis.b #1, &0x0000
         eint
         jmp .
     isr:
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 26
         .word isr
         "
    ));
    run_to(&mut mcu, 64 * 100);
    let before = r(&mcu, 15);
    assert!(before >= 98, "{before}");
    run_to(&mut mcu, 64 * 110);
    assert_eq!(r(&mcu, 15) - before, 10);
    assert!(!wdtifg(&mcu));
}

/// "When using the WDT+ in the watchdog mode, the WDTIFG flag sources a
/// reset vector interrupt": WDTIE does not make it request the interval
/// timer's. SLAU144K section 10.2.4.
#[test]
fn in_watchdog_mode_wdtifg_requests_no_interrupt() {
    let mut mcu = counting(msp430_asm!(
        "mov #0x0400, sp
         clr r15
         inc &0x0200
         cmp #1, &0x0200
         jne second
         mov #0, &0x0120
     second:
         mov #0x5a80, &0x0120
         bis.b #1, &0x0000
         eint
         jmp .
     isr:
         mov #0xbad, r15
         reti
         .section .vectors, \"a\"
         .space 2 * 26
         .word isr
         "
    ));
    finish(&mut mcu);
    assert_eq!((starts(&mcu), wdtifg(&mcu), r(&mcu, 15)), (2, true, 0));
}

/// SCG1 turns off SMCLK, SLAU144K section 2.3, and so stops the counter in
/// interval timer mode, which has no clock fail-safe, section 10.2.5. In
/// LPM0 SMCLK runs, and the interrupt wakes the CPU each interval.
#[test]
fn interval_mode_counts_in_lpm0_and_stops_in_lpm3() {
    let mut lpm0 = chip(msp430_asm!(
        "mov #0x0400, sp
         clr r15
         mov #0x5a1b, &0x0120
         bis.b #1, &0x0000
         bis #0x0018, sr
         jmp .
     isr:
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 26
         .word isr
         "
    ));
    run_to(&mut lpm0, 64 * 100);
    assert!(r(&lpm0, 15) >= 98, "{}", r(&lpm0, 15));
    let mut lpm3 = chip(msp430_asm!(
        "mov #0x0400, sp
         clr r15
         mov #0x5a1b, &0x0120
         bis.b #1, &0x0000
         bis #0x00d8, sr
         jmp .
     isr:
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 26
         .word isr
         "
    ));
    run_to(&mut lpm3, 64 * 100);
    assert_eq!(r(&lpm3, 15), 0);
    assert!(lpm3.cpu.cpu.sleeping());
}

/// The RST/NMI pin is not modelled, nor the fail-safe that counts MCLK in
/// place of ACLK without a crystal, section 10.2.5. SLAU144K section 10.2.3:
/// "The WDT+ interval should be changed together with WDTCNTCL = 1 in a
/// single instruction to avoid an unexpected immediate PUC or interrupt."
#[test]
fn what_the_model_does_not_settle_faults() {
    let unmodelled = |what| named("WDT", PeripheralFault::Unmodelled { what });
    let aclk = unmodelled(
        "the WDT+'s fail-safe, which counts MCLK in watchdog mode in place of a clock that has no \
         oscillator",
    );
    assert_eq!(fault(msp430_asm!("mov #0x5a84, &0x0120\n mov #0x5a04, &0x0120\n jmp .")), aclk);
    let ComponentFault::Peripheral { fault: PeripheralFault::Undefined { what }, .. } =
        fault(msp430_asm!("mov #0x5a80, &0x0120\n mov #0x5a83, &0x0120\n jmp ."))
    else {
        panic!("not undefined");
    };
    assert!(what.starts_with("changing the WDT+ interval without WDTCNTCL"), "{what}");
    // With the counter cleared, the interval may change.
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x5a8b, &0x0120
         mov &0x0120, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x6983);
}

/// "When NMI mode is selected and the WDTNMIES bit is changed, an NMI can be
/// generated, depending on the actual level at the RST/NMI pin. When the NMI
/// edge select bit is changed before selecting the NMI mode, no NMI is
/// generated." SLAU144K section 2.2.1.1. The first is undefined, and a write
/// that selects NMI mode and its edge together is the second.
#[test]
fn changing_wdtnmies_in_nmi_mode_is_undefined() {
    let ComponentFault::Peripheral { fault: PeripheralFault::Undefined { what }, .. } =
        fault(msp430_asm!("mov #0x5aa0, &0x0120\n mov #0x5ae0, &0x0120\n jmp ."))
    else {
        panic!("not undefined");
    };
    assert!(what.starts_with("changing WDTNMIES in NMI mode"), "{what}");
    let mcu = run(msp430_asm!(
        "mov #0x5ae0, &0x0120
         mov #0x5ae0, &0x0120
         mov.b &0x0002, r5
         mov &0x0120, r6
         jmp ."
    ));
    assert_eq!((r(&mcu, 5) & u16::from(ifg1::NMIIFG), r(&mcu, 6)), (0, 0x69E0));
}
