//! The MSP430FR2433's errata, SLAZ664S, at the core and the chip. Each test
//! quotes its advisory.
//!
//! The programs run from 0C400h. TA0CCTL0 at 0382h requests Timer0_A3's
//! interrupt with CCIE and CCIFG set, SLASE59F table 6-35, and SFRIFG1 at
//! 0102h holds VMAIFG in bit 3, table 6-25.

use microsim_asm::msp430_asm;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{MAX_CYCLES, config, fault, load, of_u1, r, run};

/// What the core found unpredictable in the program `elf`, which it faults
/// on.
fn unpredictable(elf: &[u8]) -> &'static str {
    match fault(elf) {
        ComponentFault::Unpredictable { what, .. } => what,
        other => panic!("{other:?}"),
    }
}

// ---- CPU ----

/// CPU21: "When an active interrupt service request is pending and the POPM
/// instruction is used to set the Status Register (SR) and initiate entry
/// into a low power mode, the device may hang up." Timer0_A3's request is
/// pending with GIE clear, and POPM sets CPUOFF.
#[test]
fn popm_of_sr_into_a_low_power_mode_while_an_interrupt_is_pending_faults() {
    let what = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x0011, &0x0382
         push #0x0010
         popm.w #1, r2
         jmp ."
    ));
    assert!(what.contains("CPU21"), "{what}");
}

/// Without a request, POPM of SR enters LPM0 as it should.
#[test]
fn popm_of_sr_into_a_low_power_mode_sleeps_without_a_request() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         push #0x0010
         popm.w #1, r2
         jmp ."
    ));
    assert_eq!(r(&mcu, 2), 0x0010);
}

/// CPU22: "When using the indirect addressing mode in an instruction with
/// the Program Counter (PC) as the source operand, the instruction that
/// follows immediately does not get executed", for MOV and MOVA alike.
#[test]
fn an_indirect_source_through_the_pc_faults() {
    let mov = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov @pc, r7
         add #1, r4
         jmp ."
    ));
    assert!(mov.contains("CPU22"), "{mov}");
    let mova = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mova @pc, r7
         add #1, r4
         jmp ."
    ));
    assert!(mova.contains("CPU22"), "{mova}");
}

/// CPU40: "If the value at the memory location immediately following a
/// jump/conditional jump instruction is 0X40h or 0X50h (where X = don't
/// care) ... the PC value is auto-incremented by 2 after the jump
/// instruction is executed", as with the advisory's 0140h after JNZ.
#[test]
fn a_jump_followed_by_0x40h_or_0x50h_faults() {
    let after_jnz = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #1, r6
         dec r6
         jnz skip
         .word 0x0140
     skip:
         jmp ."
    ));
    assert!(after_jnz.contains("CPU40"), "{after_jnz}");
    let after_jmp = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "jmp skip
         .word 0x0f50
     skip:
         jmp ."
    ));
    assert!(after_jmp.contains("CPU40"), "{after_jmp}");
}

/// Another word after a jump, 0141h, is no erratum.
#[test]
fn a_jump_followed_by_another_word_runs() {
    run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "jmp skip
         .word 0x0141
     skip:
         jmp ."
    ));
}

/// CPU46: "When the POPM assembly instruction is executed, the last Stack
/// Pointer increment is followed by an unintended read access to the
/// memory. If this read access is performed on vacant memory, the VMAIFG
/// will be set", as POPM up to the top of RAM, 3000h, does. POP does not.
#[test]
fn popm_up_to_the_top_of_ram_sets_vmaifg() {
    let popm = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x2ffe, sp
         mov #5, &0x2ffe
         popm.w #1, r5
         mov &0x0102, r6
         jmp ."
    ));
    assert_eq!((r(&popm, 5), r(&popm, 6) & 0x08), (5, 0x08));
    let pop = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x2ffe, sp
         mov #5, &0x2ffe
         pop r5
         mov &0x0102, r6
         jmp ."
    ));
    assert_eq!((r(&pop, 5), r(&pop, 6) & 0x08), (5, 0));
}

// ---- CS and PMM ----

/// The erratum that the program `elf` met the conditions of, which it faults
/// on.
fn erratum(elf: &[u8]) -> &'static str {
    match fault(elf) {
        ComponentFault::Finding { kind: FindingKind::Erratum, by, .. } => by,
        other => panic!("{other:?}"),
    }
}

/// CS13: "Device may enter lockup state or execute unintentional code
/// during transition from AM to LPM3/4 if DCO frequency is above 2 MHz",
/// "if an interrupt event or request occurs at the same time". CSCTL1 at
/// 0182h selects 8 MHz with DCORSEL 3, SLAU445I section 3.3.2, and LPM3
/// sets CPUOFF, SCG0 and SCG1 with Timer0_A3's request pending. CSCTL2 at
/// 0184h sets FLLN to 243 for 244 times REFO's 32768 Hz, while SCG0 holds the
/// FLL off. WDTCTL at 01CCh holds the watchdog, which counts SMCLK.
#[test]
fn entering_lpm3_at_8_mhz_with_a_request_is_a_finding() {
    let by = erratum(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis #0x0040, r2
         mov #0x0037, &0x0182
         mov #0x00f3, &0x0184
         bic #0x0040, r2
         mov #0x0011, &0x0382
         bis #0x00d0, r2
         jmp ."
    ));
    assert_eq!(by, "SLAZ664S CS13");
}

/// Below CS13's 2 MHz, or into LPM0, or with nothing requested, the chip
/// enters the mode as it should.
#[test]
fn entering_lpm3_meets_cs13_only_above_2_mhz_with_a_request() {
    let at_2_mhz = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0x0011, &0x0382
         bis #0x00d0, r2
         jmp ."
    ));
    assert_eq!(r(&at_2_mhz, 2), 0x00d0);
    let into_lpm0 = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis #0x0040, r2
         mov #0x0037, &0x0182
         mov #0x00f3, &0x0184
         bic #0x0040, r2
         mov #0x0011, &0x0382
         bis #0x0010, r2
         jmp ."
    ));
    assert_eq!(r(&into_lpm0, 2), 0x0010);
    let unrequested = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis #0x0040, r2
         mov #0x0037, &0x0182
         mov #0x00f3, &0x0184
         bic #0x0040, r2
         bis #0x00d0, r2
         jmp ."
    ));
    assert_eq!(r(&unrequested, 2), 0x00d0);
}

/// PMM32: "Device may enter lockup state during wake-up from LPM3 or LPM4"
/// if "the device is transitioning from AM to LPM3/4 with an interrupt
/// request pending" while "Neither MODCLK nor SMCLK are running" and
/// "SMCLK is configured with a different frequency than MCLK". DIVS in
/// CSCTL5 at 018Ah divides SMCLK by 2, SLAU445I section 3.3.6.
#[test]
fn entering_lpm3_with_smclk_divided_and_a_request_is_a_finding() {
    let by = erratum(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis #0x0010, &0x018a
         mov #0x0011, &0x0382
         bis #0x00d0, r2
         jmp ."
    ));
    assert_eq!(by, "SLAZ664S PMM32");
}

/// Without a request, the chip enters LPM3 with SMCLK divided.
#[test]
fn entering_lpm3_with_smclk_divided_sleeps_without_a_request() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis #0x0010, &0x018a
         bis #0x00d0, r2
         jmp ."
    ));
    assert_eq!(r(&mcu, 2), 0x00d0);
}

/// PMM32 does not apply while SMCLK runs, as Timer0_A3 counting it in up
/// mode requests it with SMCLKREQEN set after a reset, SLAU445I section
/// 3.3.9. SMCLKOFF in CSCTL5 turns it off nonetheless. TA0CTL at 0380h
/// selects SMCLK and up mode, TA0CCR0 at 0392h the period. The programs wait
/// for FLLUNLOCK in CSCTL7 at 018Eh to clear, as SMCLK's frequency is not
/// known before the FLL locks, here in 1 ms.
#[test]
fn pmm32_applies_only_while_smclk_is_not_running() {
    let locking = || config().param("tFLL,lock", Time::from_ms(1)).unwrap();
    let mut running = load(
        locking(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x3000, sp
             mov #0x5a80, &0x01cc
             bis #0x0010, &0x018a
         wait:
             bit #0x0300, &0x018e
             jnz wait
             mov #1000, &0x0392
             mov #0x0210, &0x0380
             mov #0x0011, &0x0382
             bis #0x00d0, r2
             jmp ."
        ),
    );
    let stop = running.advance_to(Time::from_ms(2));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(r(&running, 2) & 0x00f0, 0x00d0);
    let stop = load(
        locking(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x3000, sp
             mov #0x5a80, &0x01cc
             bis #0x0110, &0x018a
         wait:
             bit #0x0300, &0x018e
             jnz wait
             mov #1000, &0x0392
             mov #0x0210, &0x0380
             mov #0x0011, &0x0382
             bis #0x00d0, r2
             jmp ."
        ),
    )
    .advance_to(Time::from_ms(2));
    let ComponentFault::Finding { kind, by, .. } = of_u1(stop.unwrap_err()) else {
        panic!("no finding")
    };
    assert_eq!((kind, by), (FindingKind::Erratum, "SLAZ664S PMM32"));
}

// ---- GC ----

/// GC4: "During execution from FRAM a non-existent uncorrectable bit error
/// can be detected and trigger a PUC if the uncorrectable bit error
/// detection flag is set (GCCTL0.UBDRSTEN = 1)" with "MCLK is sourced from
/// DCO frequency of 16 MHz". FRCTL0 at 01A0h takes the password and NWAITS 1,
/// and GCCTL0 at 01A4h UBDRSTEN with FRPWR and FRLPMPWR, SLAU445I tables 6-2
/// and 6-3. DCORSEL 5 and FLLN 487 give 488 times 32768 Hz.
#[test]
fn ubdrsten_while_running_from_fram_at_16_mhz_is_a_finding() {
    let by = erratum(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0xa510, &0x01a0
         bis #0x0040, r2
         mov #0x003b, &0x0182
         mov #0x01e7, &0x0184
         bic #0x0040, r2
         mov #0x0086, &0x01a4
         jmp ."
    ));
    assert_eq!(by, "SLAZ664S GC4");
}

/// GC4 is one finding while its conditions hold, here allowed so that the
/// run goes on.
#[test]
fn gc4_is_found_once_while_its_conditions_hold() {
    let mut mcu = load(
        config(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x3000, sp
             mov #0x5a80, &0x01cc
             mov #0xa510, &0x01a0
             bis #0x0040, r2
             mov #0x003b, &0x0182
             mov #0x01e7, &0x0184
             bic #0x0040, r2
             mov #0x0086, &0x01a4
             mov #10, r5
         again:
             dec r5
             jnz again
             jmp ."
        ),
    );
    mcu.sim.allow(FindingKind::Erratum);
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(found(&mcu, "SLAZ664S GC4"), 1);
}

/// How many findings of the erratum `by` the run of `mcu` met.
fn found(mcu: &Standalone, by: &str) -> usize {
    mcu.sim.findings().iter().filter(|f| f.kind == FindingKind::Erratum && f.by == by).count()
}

/// GC4 applies only above 12 MHz, "Set the MCLK to maximum 12MHz" being its
/// workaround, and only to execution from FRAM: the program that sets
/// UBDRSTEN at 16 MHz runs from RAM at 2000h.
#[test]
fn gc4_applies_only_above_12_mhz_from_fram() {
    let at_8_mhz = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0xa500, &0x01a0
         bis #0x0040, r2
         mov #0x0037, &0x0182
         mov #0x00f3, &0x0184
         bic #0x0040, r2
         mov #0x0086, &0x01a4
         mov &0x01a4, r5
         jmp ."
    ));
    assert_eq!(r(&at_8_mhz, 5), 0x0086);
    let from_ram = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0xa510, &0x01a0
         bis #0x0040, r2
         mov #0x003b, &0x0182
         mov #0x01e7, &0x0184
         bic #0x0040, r2
         mov #0x40b2, &0x2000
         mov #0x0086, &0x2002
         mov #0x01a4, &0x2004
         mov #0x3fff, &0x2006
         br #0x2000"
    ));
    assert_eq!(r(&from_ram, 0), 0x2006);
}

/// GC5: "The FRAM bit error detection may indicate bit errors, even the
/// memory has no failure, after wakeup from LPM1/2/3/4", "only if" UBDRSTEN,
/// UBDIE or CBDIE is set. GCCTL0 takes CBDIE, and Timer0_A3's request wakes
/// the chip from LPM3 into its handler at vector 60, SLASE59F table 6-4.
#[test]
fn a_wake_up_from_lpm3_with_cbdie_is_a_finding() {
    let by = erratum(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0xa500, &0x01a0
         mov #0x0026, &0x01a4
         mov #0x0011, &0x0382
         bis #0x00d8, r2
         jmp .
     isr:
         jmp .
         .section .vectors, \"a\"
         .space 2 * 60
         .word isr
         "
    ));
    assert_eq!(by, "SLAZ664S GC5");
}

/// GC5 applies neither without GCCTL0's bits nor to a wake-up from LPM0, nor
/// to clearing SCG0 while the CPU runs. The handler runs with SCG0 as it
/// was, SLAU445I section 1.3.4.1.
#[test]
fn gc5_applies_only_with_ecc_enabled_from_lpm1_to_lpm4() {
    let disabled = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0x0011, &0x0382
         bis #0x00d8, r2
         jmp .
     isr:
         jmp .
         .section .vectors, \"a\"
         .space 2 * 60
         .word isr
         "
    ));
    assert_eq!(r(&disabled, 2) & 0x00f0, 0x0040);
    let from_lpm0 = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0xa500, &0x01a0
         mov #0x0026, &0x01a4
         mov #0x0011, &0x0382
         bis #0x0018, r2
         jmp .
     isr:
         jmp .
         .section .vectors, \"a\"
         .space 2 * 60
         .word isr
         "
    ));
    assert_eq!(r(&from_lpm0, 2) & 0x00f0, 0);
    let scg0 = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov #0xa500, &0x01a0
         mov #0x0026, &0x01a4
         bis #0x0040, r2
         bic #0x0040, r2
         jmp ."
    ));
    assert_eq!(r(&scg0, 2) & 0x00f0, 0);
}

/// A BOR clears GCCTL0's CBDIE, figure 6-4, so that GC5 no longer applies:
/// here PMMSWBOR in PMMCTL0 at 0120h, SLAU445I section 2.3.1. SYSRSTIV at
/// 015Eh gives 02h after power-on and 06h after PMMSWBOR, SLASE59F table
/// 6-9.
#[test]
fn gc5_no_longer_applies_after_a_bor() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         cmp #0x02, &0x015e
         jne second
         mov #0xa500, &0x01a0
         mov #0x0026, &0x01a4
         mov.b #0xa5, &0x0121
         bis.b #0x04, &0x0120
     second:
         mov #0x0011, &0x0382
         bis #0x00d8, r2
         jmp .
     isr:
         jmp .
         .section .vectors, \"a\"
         .space 2 * 60
         .word isr
         "
    ));
    assert_eq!(r(&mcu, 2) & 0x00f0, 0x0040);
}

/// A PUC keeps GCCTL0's CBDIE, figure 6-4, so that GC5 still applies: here
/// a wrong password to WDTCTL, for which SYSRSTIV gives 18h, SLASE59F table
/// 6-9.
#[test]
fn gc5_still_applies_after_a_puc() {
    let by = erratum(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         cmp #0x02, &0x015e
         jne second
         mov #0xa500, &0x01a0
         mov #0x0026, &0x01a4
         mov #0, &0x01cc
     second:
         mov #0x0011, &0x0382
         bis #0x00d8, r2
         jmp .
     isr:
         jmp .
         .section .vectors, \"a\"
         .space 2 * 60
         .word isr
         "
    ));
    assert_eq!(by, "SLAZ664S GC5");
}
