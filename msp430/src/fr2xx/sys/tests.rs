//! The user NMI of the MSP430FR2433, from its oscillator fault, through
//! firmware. SLAU445I sections 1.3.1, 1.3.7 and 3.2.13, and SLASE59F table
//! 6-9.
//!
//! After a reset the FLL's reference is XT1, which has no crystal, so XT1OFFG
//! and OFIFG are set until firmware selects the REFO and clears them. Each
//! program first holds the watchdog. The user NMI's vector is 61, at 0FFFAh.

use microsim_asm::msp430_asm;
use microsim_core::ComponentFault;
use microsim_core::sim::Time;

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, of_u1, r};
use crate::fr2xx::sfr::{IFG1, ifg1};
use crate::fr2xx::sys::Shared;

/// The chip after it ran `elf` for 200 µs.
fn ran(elf: &[u8]) -> Standalone {
    let mut mcu = load(config(), elf);
    mcu.run_until(Time::from_us(200)).unwrap();
    mcu
}

/// The fault that `elf` stops with within 200 µs.
fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(load(config(), elf).run_until(Time::from_us(200)).unwrap_err())
}

/// OFIFG in SFRIFG1.
fn ofifg(mcu: &Standalone) -> bool {
    mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::OFIFG != 0
}

/// OFIFG with OFIE set requests the user NMI, whose handler finds it in
/// SYSUNIV as 04h, SLASE59F table 6-9. The handler here clears the fault as
/// TI's examples do, and returns. R5 has SYSUNIV, R6 the handler's runs, and
/// R7 is set once the main program carries on.
#[test]
fn an_oscillator_fault_with_ofie_requests_the_user_nmi() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         clr r6
         bis.b #2, &0x0100
         mov #1, r7
         jmp .
     unmi:
         inc r6
         mov &0x015a, r5
         mov #0x0010, &0x0186
         bic #2, &0x018e
         bic.b #2, &0x0102
         reti
         .section .vectors, \"a\"
         .space 2 * 61
         .word unmi
         "
    ));
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x04, 1, 1]);
    assert!(!ofifg(&mcu));
}

/// "When an NMI interrupt is accepted, other NMIs of that level are
/// automatically disabled", SLAU445I section 1.3.1. Reading SYSUNIV clears
/// OFIFG, but the fault, which lasts, sets it again, and its request does not
/// interrupt the handler. R6 has the handler's runs, and R8 SFRIFG1 after the
/// read.
#[test]
fn the_user_nmi_s_handler_is_not_interrupted_by_its_own_request() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         clr r6
         bis.b #2, &0x0100
         jmp .
     unmi:
         inc r6
         mov &0x015a, r5
         nop
         nop
         mov &0x0102, r8
         mov #0x0010, &0x0186
         bic #2, &0x018e
         bic.b #2, &0x0102
         reti
         .section .vectors, \"a\"
         .space 2 * 61
         .word unmi
         "
    ));
    assert_eq!(r(&mcu, 6), 1);
    assert_ne!(r(&mcu, 8) & u32::from(ifg1::OFIFG), 0);
}

/// "Disabled interrupts do not affect the SYSRSTIV, SYSSNIV, SYSUNIV
/// values", SLAU445I section 1.3.7: with OFIE clear SYSUNIV reads 0, and the
/// read leaves OFIFG set.
#[test]
fn sysuniv_reads_0_with_ofie_clear() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0xffff, r5
         mov &0x015a, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0);
    assert!(ofifg(&mcu));
}

/// "Writing to this register clears all pending user NMI flags", SLAU445I
/// table 1-20, here OFIFG once the fault is over.
#[test]
fn a_write_to_sysuniv_clears_ofifg() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0010, &0x0186
         bic #2, &0x018e
         mov #0, &0x015a
         jmp ."
    ));
    assert!(!ofifg(&mcu));
}

/// SLAU445I section 1.3.2 says when the system NMI's handler runs again if
/// it is requested as the handler returns, and nothing says it for the user
/// NMI, so that faults. Here the handler leaves the fault as it is.
#[test]
fn the_user_nmi_requested_as_its_handler_returns_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         bis.b #2, &0x0100
         jmp .
     unmi:
         mov &0x015a, r5
         reti
         .section .vectors, \"a\"
         .space 2 * 61
         .word unmi
         "
    );
    let what = "a user NMI requested again as its handler returns";
    assert_eq!(fault(elf), ComponentFault::Unmodelled { what });
}

/// SLAU445I does not say whether the RETI of a maskable interrupt's handler
/// within an NMI's ends the NMI's masking of its level, so the maskable
/// interrupt faults. Here the watchdog's interval timer interrupt within the
/// user NMI's handler, which sets WDTIFG with the watchdog held in interval
/// timer mode.
#[test]
fn a_maskable_interrupt_within_an_nmi_s_handler_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         bis.b #2, &0x0100
         jmp .
     unmi:
         mov #0x5a90, &0x01cc
         bis.b #1, &0x0100
         bis.b #1, &0x0102
         eint
         jmp .
     isr:
         reti
         .section .vectors, \"a\"
         .space 2 * 51
         .word isr
         .space 2 * 9
         .word unmi
         "
    );
    let what = "a maskable interrupt taken within an NMI's handler";
    assert_eq!(fault(elf), ComponentFault::Unmodelled { what });
}
