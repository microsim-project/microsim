//! The WDT_A of the MSP430FR2433, through firmware. SLAU445I chapter 12.
//!
//! WDTCTL is at 01CCh, SLASE59F table 6-31, SYSRSTIV at 015Eh, SFRIE1 at 0100h
//! and SFRIFG1 at 0102h. The interval timer interrupt is vector 51, at
//! 0FFE6h, SLASE59F table 6-2. The FLL locks in 1 ms rather than tFLL,lock's
//! typical 280 ms, unless a test says otherwise.

use microsim_asm::msp430_asm;
use microsim_core::chip::Memory;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, named, of_u1, r};
use crate::fr2xx::sys::Shared;

/// The chip with `elf` loaded, the FLL locking in 1 ms.
fn chip(elf: &[u8]) -> Standalone {
    load(config().param("tFLL,lock", Time::from_ms(1)).unwrap(), elf)
}

/// Run the chip to `us` µs after power-on.
fn run_to(mcu: &mut Standalone, us: u64) {
    mcu.run_until(Time::from_us(us)).unwrap();
}

/// The fault that `elf` stops with within 10 ms.
fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(chip(elf).run_until(Time::from_ms(10)).unwrap_err())
}

/// After a PUC the WDT_A is in watchdog mode on SMCLK with an interval of
/// 2^15 cycles, SLAU445I section 12.2.2 and table 12-2: 31.25 ms at the
/// 1048576 Hz of SMCLK after a reset. Its PUC sets SYSRSTIV's 16h, SLASE59F
/// table 6-9, and clears WDTIFG, SLAU445I table 1-10. R5 has SYSRSTIV after
/// the reset, R6 SFRIFG1, of which WDTIFG is bit 0.
#[test]
fn the_watchdog_resets_the_chip_after_2_15_cycles_of_smclk() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #0x02, r5
         jeq wait
         mov &0x0102, r6
         mov #1, r7
         wait: jmp wait"
    ));
    run_to(&mut mcu, 31_200);
    assert_eq!(r(&mcu, 7), 0, "not yet");
    run_to(&mut mcu, 31_400);
    assert_eq!([r(&mcu, 5), r(&mcu, 6) & 1, r(&mcu, 7)], [0x16, 0, 1]);
}

/// A change of SMCLK is "synchronized … to avoid critical race conditions",
/// SLAU445I section 3.2.14, so the watchdog counts on across one: here the
/// FLL locks SMCLK from 1048576 Hz to 244 × 32768 Hz, as TI's examples lock
/// it at 8 MHz, while the watchdog counts its 2^15 cycles. The few before the
/// change count at the old rate, the rest at the new: the timeout comes after
/// about 4.1 ms, against 31.25 ms without the change, and after the FLL has
/// locked, so its time is known. R5 has SYSRSTIV after the reset.
#[test]
fn the_watchdog_counts_on_across_a_change_of_smclk() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #0x16, r5
         jeq done
         bis #0x40, sr
         mov #0x10, &0x0186
         mov #0, &0x0180
         mov #0x0037, &0x0182
         mov #243, &0x0184
         nop
         nop
         nop
         bic #0x40, sr
         wait: jmp wait
         done: mov #0x5a80, &0x01cc
         mov #1, r7
         jmp ."
    ));
    run_to(&mut mcu, 4_000);
    assert_eq!(r(&mcu, 7), 0, "not yet");
    run_to(&mut mcu, 4_200);
    assert_eq!([r(&mcu, 5), r(&mcu, 7)], [0x16, 1]);
}

/// The interval timer counts the cycles of SMCLK before a change at the old
/// rate: here 30 of its 2^6 at 1048576 Hz, and the rest after CSCTL5's DIVS
/// is set to 011b, /8, table 3-8. The core polls WDTIFG every 7 cycles of
/// MCLK after the change, R6 counting the polls: about 34 × 8 cycles, against
/// 64 × 8 had the change come first and 34 had it not come.
#[test]
fn the_interval_timer_counts_the_cycles_before_a_change_of_smclk_at_the_old_rate() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x5a1f, &0x01cc
         mov #10, r4
     delay:
         dec r4
         jnz delay
         bis #0x0030, &0x018a
         clr r6
     poll:
         inc r6
         bit #1, &0x0102
         jz poll
         jmp ."
    ));
    run_to(&mut mcu, 3_000);
    let polls = r(&mcu, 6);
    assert!((36..=40).contains(&polls), "{polls}");
}

/// A timeout counted on SMCLK from the DCO before the FLL has locked comes at
/// a time that is not known, SLASE59F table 5-5 giving tFLL,lock as 280 ms.
#[test]
fn a_timeout_before_the_fll_locks_is_a_finding() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "jmp .");
    let stop = load(config(), elf).run_until(Time::from_ms(40)).unwrap_err();
    let ComponentFault::Finding { kind, by, .. } = of_u1(stop) else { panic!("no finding") };
    assert_eq!((kind, by), (FindingKind::UnknownFrequency, "the WDT_A"));
}

/// "Setting WDTHOLD = 1 when the WDT is not in use conserves power", and it
/// stops the timer, SLAU445I table 12-2. `WDTPW | WDTHOLD`, as TI's examples
/// stop it, also changes WDTIS without WDTCNTCL, which is safe as the counter
/// does not count with it, section 12.2.3.
#[test]
fn wdthold_stops_the_watchdog() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         jmp ."
    ));
    run_to(&mut mcu, 100_000);
    assert_eq!(r(&mcu, 5), 0x02, "no reset since power-on");
}

/// "A write to WDTCTL with any value other than 05Ah in the upper byte is a
/// password violation and causes a PUC", and so does "Writing a byte wide to
/// upper or lower byte", SLAU445I section 12.2: SYSRSTIV's 18h, SLASE59F
/// table 6-9. R5 has SYSRSTIV after the reset.
#[test]
fn a_password_violation_causes_a_puc() {
    let wrong = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #0x02, r5
         jne done
         mov #0x1280, &0x01cc
         done: jmp ."
    );
    let byte = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #0x02, r5
         jne done
         mov.b #0x80, &0x01cc
         done: jmp ."
    );
    for elf in [wrong, byte] {
        let mut mcu = chip(elf);
        run_to(&mut mcu, 1_000);
        assert_eq!(r(&mcu, 5), 0x18);
    }
}

/// WDTCTL reads 069h in its upper byte, and "A byte read of the WDTCTL high
/// or low byte returns the value of the low byte", SLAU445I section 12.2.
#[test]
fn a_byte_read_of_wdtctl_gives_its_lower_byte() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x01cc, r5
         mov.b &0x01cd, r6
         mov.b &0x01cc, r7
         mov #0x5a80, &0x01cc
         jmp ."
    ));
    run_to(&mut mcu, 1_000);
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x6904, 0x04, 0x04]);
}

/// In interval timer mode the WDT_A sets WDTIFG at the end of each interval,
/// which with WDTIE requests its interrupt, and entering the handler clears
/// WDTIFG, SLAU445I sections 12.2.3 and 12.2.4. Here ACLK, the REFO at 32768
/// Hz, ÷2^6: an interval of 1953 µs.
#[test]
fn interval_mode_requests_its_interrupt_each_interval() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         clr r15
         mov #0x5a3f, &0x01cc
         bis.b #1, &0x0100
         eint
         jmp .
     isr:
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 51
         .word isr
         "
    ));
    run_to(&mut mcu, 1_953 * 100 + 100);
    let before = r(&mcu, 15);
    assert_eq!(before, 100);
    run_to(&mut mcu, 1_953 * 110 + 100);
    assert_eq!(r(&mcu, 15) - before, 10);
    let wdtifg = mcu.chip.shared::<Shared>().sfr[1] & 1;
    assert_eq!(wdtifg, 0);
}

/// The interval timer's interrupts in the first 20 ms, counting ACLK ÷2^6 as
/// in [`interval_mode_requests_its_interrupt_each_interval`], with CSCTL8 set
/// to `csctl8` while it counts and the CPU then in LPM4.
fn counted_in_lpm4(csctl8: u16) -> u32 {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         clr r15
         mov #0x5a3f, &0x01cc
         bis.b #1, &0x0100
         mov &0xc500, &0x0190
         bis #0xf8, sr
         jmp .
     isr:
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 51
         .word isr
         "
    ));
    mcu.mem.debug_write(0xC500, Size::Half, csctl8.into()).unwrap().unwrap();
    run_to(&mut mcu, 20_000);
    r(&mcu, 15)
}

/// OSCOFF in LPM4 stops ACLK unless a peripheral requests it with CSCTL8's
/// ACLKREQEN set, SLAU445I section 3.2.12 and table 3-11. The interval timer
/// hears of a change of CSCTL8 while it counts: with ACLKREQEN cleared, at
/// 0006h, it stops in LPM4.
#[test]
fn aclkreqen_cleared_while_counting_stops_aclk_for_the_interval_timer_in_lpm4() {
    assert_eq!(counted_in_lpm4(0x0007), 10);
    assert_eq!(counted_in_lpm4(0x0006), 0);
}

/// In watchdog mode the WDT_A requests its clock directly, SLAU445I figure
/// 3-5, so SMCLK runs in LPM4 and the watchdog resets the chip, "the
/// low-power modes may be affected by the choice for the WDT_A clock",
/// section 12.2.5. The program waits for the FLL to lock first.
#[test]
fn watchdog_mode_counts_on_in_lpm4() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #0x02, r5
         jne done
         wait: bit #0x0300, &0x018e
         jnz wait
         bis #0xf0, sr
         done: jmp ."
    ));
    run_to(&mut mcu, 40_000);
    assert_eq!(r(&mcu, 5), 0x16);
}

/// The interval timer's interrupts in the first 3 ms, 64 cycles of SMCLK
/// each, while the CPU sleeps in LPM3 with CSCTL8 = `csctl8`.
fn counted_in_lpm3(csctl8: u16) -> u32 {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         clr r15
         mov #0x5a80, &0x01cc
         mov &0xc500, &0x0190
         wait: bit #0x0300, &0x018e
         jnz wait
         mov #0x5a1f, &0x01cc
         bis.b #1, &0x0100
         bis #0xd8, sr
         jmp .
     isr:
         inc r15
         reti
         .section .vectors, \"a\"
         .space 2 * 51
         .word isr
         "
    ));
    mcu.mem.debug_write(0xC500, Size::Half, csctl8.into()).unwrap().unwrap();
    run_to(&mut mcu, 3_000);
    r(&mcu, 15)
}

/// The interval timer requests SMCLK as a peripheral does, SLAU445I section
/// 3.2.12: in LPM3, SCG1 stops SMCLK unless SMCLKREQEN lets the request keep
/// it, table 3-2.
#[test]
fn smclkreqen_keeps_smclk_for_the_interval_timer_in_lpm3() {
    assert!(counted_in_lpm3(0x0007) > 0);
    assert_eq!(counted_in_lpm3(0x0003), 0);
}

/// SLASE59F table 6-8 reserves WDTSSEL = 11b.
#[test]
fn the_reserved_clock_source_is_undefined() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #0x5a60, &0x01cc\n jmp .");
    let what = "WDTSSEL = 11b, which SLASE59F table 6-8 reserves";
    assert_eq!(fault(elf), named("WDT", PeripheralFault::Undefined { what }));
}

/// "The watchdog timer interval should be changed together with WDTCNTCL =
/// 1 in a single instruction to avoid an unexpected immediate PUC or
/// interrupt. The watchdog timer should be halted before changing the clock
/// source to avoid a possible incorrect interval", SLAU445I section 12.2.3.
#[test]
fn changing_the_interval_or_clock_without_wdtcntcl_is_undefined() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "nop
         mov #0x5a05, &0x01cc
         jmp ."
    );
    let what = "changing the WDT_A's interval without WDTCNTCL, which SLAU445I section 12.2.3 \
                says may cause an unexpected immediate PUC or interrupt";
    assert_eq!(fault(elf), named("WDT", PeripheralFault::Undefined { what }));
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "nop
         mov #0x5a24, &0x01cc
         jmp ."
    );
    let what = "changing the WDT_A's clock while it counts, which SLAU445I section 12.2.3 says \
                may give an incorrect interval";
    assert_eq!(fault(elf), named("WDT", PeripheralFault::Undefined { what }));
}

/// The counter held at a count other than 0 counts again with another
/// interval only after WDTCNTCL, SLAU445I section 12.2.3.
#[test]
fn counting_again_with_another_interval_without_wdtcntcl_is_undefined() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "nop
         mov #0x5a84, &0x01cc
         mov #0x5a05, &0x01cc
         jmp ."
    );
    let what = "changing the WDT_A's interval without WDTCNTCL, which SLAU445I section 12.2.3 \
                says may cause an unexpected immediate PUC or interrupt";
    assert_eq!(fault(elf), named("WDT", PeripheralFault::Undefined { what }));
}
