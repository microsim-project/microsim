//! Reset, interrupts and the low-power modes. SLAU144K sections 2.1 to 2.3.

use microsim_asm::msp430_asm;

use super::{machine, word};
use crate::bare::{Machine, Stepped, Stop};
use crate::cpu::{RESET_VECTOR, VECTORS};
use crate::flag::{C, CPUOFF, GIE, N, OSCOFF, SCG0, SCG1, V, Z};
use crate::{Requests, Step};

/// The word of vector `n`.
fn vector(m: &Machine, n: u32) -> u16 {
    m.mem.peek_word(VECTORS + 2 * n).unwrap()
}

/// Run `steps` steps.
fn run_steps(m: &mut Machine, steps: usize) {
    for _ in 0..steps {
        m.step().unwrap();
    }
}

/// A maskable request for vector `n`.
fn maskable(n: u32) -> Requests {
    Requests { maskable: 1 << n, nonmaskable: 0 }
}

/// The reset loads the PC from 0FFFEh, in 4 cycles, with SR 0. SLAU144K
/// section 2.1.2 and table 3-14.
#[test]
fn reset_loads_the_pc_from_the_reset_vector_in_4_cycles() {
    let mut m = Machine::new();
    m.mem.poke(RESET_VECTOR, 0x34);
    m.mem.poke(RESET_VECTOR + 1, 0xC2);
    m.reset();
    assert_eq!(m.step(), Ok(Stepped::Cycles(4)));
    let r = m.cpu.registers();
    assert_eq!((r.pc(), r.sr()), (0xC234, 0));
    assert_eq!(m.cycles(), 4);
}

/// "If the reset vectors content is 0FFFFh the device will be disabled",
/// as with erased flash. SLAU144K section 2.1.2.
#[test]
fn a_reset_vector_of_0ffffh_disables_the_device() {
    let mut m = Machine::new();
    m.reset();
    assert_eq!(m.step(), Ok(Stepped::Disabled));
    assert_eq!(m.run(10), Ok(Stop::Disabled));
    assert_eq!(m.cycles(), 0);
}

/// Taking an interrupt pushes the PC and SR, clears SR's GIE, CPUOFF,
/// OSCOFF and SCG1 along with the status bits, and loads the PC from the
/// vector, in 6 cycles. SLAU144K sections 2.2.3.1 and 2.3.1, and table
/// 3-14. Section 2.2.3.1 says "The SR is cleared", section 2.3.1 that
/// SCG0 is not: the core follows section 2.3.1.
#[test]
fn taking_an_interrupt_pushes_pc_and_sr_and_clears_sr_but_scg0() {
    let mut m = machine(msp430_asm!(
        "
        mov #0x0400, sp
        mov #0x01ef, sr ; all but CPUOFF
        nop
        jmp .
    isr:
        jmp .
        .section .vectors, \"a\"
        .space 2 * 5
        .word isr
        "
    ));
    run_steps(&mut m, 3);
    let pc = m.cpu.registers().pc();
    m.cpu.set_requests(maskable(5));
    assert_eq!(m.cpu.step(&mut m.mem), Ok(Step::Entered { vector: 5, cycles: 6 }));
    let r = m.cpu.registers();
    assert_eq!((r.pc(), r.sp(), r.sr()), (vector(&m, 5), 0x03FC, SCG0));
    assert_eq!(word(&m, 0x03FE), pc, "the PC of the next instruction");
    let sr = V | SCG1 | SCG0 | OSCOFF | GIE | N | Z | C;
    assert_eq!(word(&m, 0x03FC), sr);
}

/// RETI pops SR, then the PC, in 5 cycles: the program carries on where
/// the interrupt left it, with its SR. SLAU144K section 3.4.6.37 and table
/// 3-14.
#[test]
fn reti_returns_to_the_interrupted_program_with_its_sr() {
    let mut m = machine(msp430_asm!(
        "
        mov #0x0400, sp
        eint
        setc
        inc r5
        jmp .
    isr:
        clrc
        reti
        .section .vectors, \"a\"
        .space 2 * 2
        .word isr
        "
    ));
    run_steps(&mut m, 3);
    let pc = m.cpu.registers().pc();
    m.cpu.set_requests(maskable(2));
    assert_eq!(m.step(), Ok(Stepped::Cycles(6)));
    m.cpu.set_requests(Requests::default());
    assert_eq!(m.step(), Ok(Stepped::Cycles(1)), "CLRC");
    assert_eq!(m.step(), Ok(Stepped::Cycles(5)), "RETI");
    let r = m.cpu.registers();
    assert_eq!((r.pc(), r.sp(), r.sr()), (pc, 0x0400, GIE | C));
    m.step().unwrap();
    assert_eq!(m.cpu.registers().r[5], 1);
}

/// Of the requests, the highest vector is taken first: "The higher the
/// address, the higher the priority". SLAU144K section 2.2, table 2-1.
#[test]
fn the_highest_vector_is_taken_first() {
    let mut m = machine(msp430_asm!("mov #0x0400, sp\n eint\n nop\n jmp ."));
    run_steps(&mut m, 3);
    m.cpu.set_requests(Requests { maskable: 1 << 3 | 1 << 9 | 1 << 4, nonmaskable: 0 });
    assert_eq!(m.cpu.next_interrupt(), Some(9));
}

/// A maskable interrupt waits while GIE is clear. A non-maskable one is
/// taken anyway. SLAU144K sections 2.2.2 and 2.2.3.
#[test]
fn only_non_maskable_interrupts_are_taken_with_gie_clear() {
    let mut m = machine(msp430_asm!("mov #0x0400, sp\n nop\n jmp ."));
    run_steps(&mut m, 1);
    m.cpu.set_requests(maskable(10));
    assert_eq!(m.cpu.next_interrupt(), None);
    assert_eq!(m.step(), Ok(Stepped::Cycles(1)), "the NOP");
    m.cpu.set_requests(Requests { maskable: 1 << 10, nonmaskable: 1 << 14 });
    assert_eq!(m.cpu.next_interrupt(), Some(14));
}

/// "The instruction following the enable interrupt instruction (EINT) is
/// always executed, even if an interrupt service request is pending".
/// SLAU144K section 3.4.6.20.
#[test]
fn the_instruction_after_eint_runs_before_an_interrupt() {
    let mut m = machine(msp430_asm!("mov #0x0400, sp\n eint\n inc r5\n jmp ."));
    run_steps(&mut m, 1);
    m.cpu.set_requests(maskable(1));
    assert_eq!(m.step(), Ok(Stepped::Cycles(1)), "EINT");
    assert_eq!(m.cpu.next_interrupt(), None);
    assert_eq!(m.step(), Ok(Stepped::Cycles(1)), "INC");
    assert_eq!(m.cpu.registers().r[5], 1);
    assert_eq!(m.cpu.next_interrupt(), Some(1));
}

/// An interrupt can still come right after DINT: "the DINT should be
/// executed at least one instruction before the beginning of the
/// uninterruptible sequence". SLAU144K section 3.4.6.19.
#[test]
fn an_interrupt_can_come_right_after_dint() {
    let mut m = machine(msp430_asm!("mov #0x0400, sp\n eint\n nop\n dint\n nop\n jmp ."));
    run_steps(&mut m, 3);
    m.cpu.set_requests(maskable(1));
    assert_eq!(m.cpu.next_interrupt(), Some(1), "before DINT");
    m.cpu.set_requests(Requests::default());
    assert_eq!(m.step(), Ok(Stepped::Cycles(1)), "DINT");
    m.cpu.set_requests(maskable(1));
    assert_eq!(m.cpu.next_interrupt(), Some(1), "right after DINT");
    m.cpu.set_requests(Requests::default());
    m.step().unwrap();
    m.cpu.set_requests(maskable(1));
    assert_eq!(m.cpu.next_interrupt(), None, "one instruction after DINT");
}

/// With CPUOFF set the CPU stops: steps take no time and the PC stays.
/// SLAU144K section 2.3.
#[test]
fn cpuoff_stops_the_cpu() {
    let mut m = machine(msp430_asm!("mov #0x0400, sp\n bis #0x0018, sr\n inc r5\n jmp ."));
    assert_eq!(m.run(100), Ok(Stop::Asleep));
    let pc = m.cpu.registers().pc();
    assert_eq!(m.step(), Ok(Stepped::Cycles(0)));
    assert_eq!((m.cpu.registers().pc(), m.cpu.registers().r[5]), (pc, 0));
    assert!(m.cpu.sleeping());
}

/// An interrupt wakes the CPU, and RETI puts it back to sleep with the SR
/// it pushed. SLAU144K section 2.3, figure 2-9.
#[test]
fn reti_returns_to_sleep() {
    let mut m = machine(msp430_asm!(
        "
        mov #0x0400, sp
        bis #0x0018, sr
        inc r5
        jmp .
    isr:
        inc r6
        reti
        .section .vectors, \"a\"
        .space 2 * 4
        .word isr
        "
    ));
    assert_eq!(m.run(100), Ok(Stop::Asleep));
    m.cpu.set_requests(maskable(4));
    assert_eq!(m.step(), Ok(Stepped::Cycles(6)));
    assert!(!m.cpu.sleeping());
    m.cpu.set_requests(Requests::default());
    assert_eq!(m.run(100), Ok(Stop::Asleep));
    let r = m.cpu.registers();
    assert_eq!((r.r[5], r.r[6], r.sr()), (0, 1, CPUOFF | GIE));
}

/// A service routine that clears CPUOFF in the SR on the stack makes the
/// program carry on after RETI. SLAU144K section 2.3.2.
#[test]
fn clearing_cpuoff_on_the_stack_wakes_the_program() {
    let mut m = machine(msp430_asm!(
        "
        mov #0x0400, sp
        bis #0x0018, sr
        inc r5
        jmp .
    isr:
        bic #0x0010, 0(sp)
        reti
        .section .vectors, \"a\"
        .space 2 * 4
        .word isr
        "
    ));
    assert_eq!(m.run(100), Ok(Stop::Asleep));
    m.cpu.set_requests(maskable(4));
    m.step().unwrap();
    m.cpu.set_requests(Requests::default());
    assert_eq!(m.run(100), Ok(Stop::Halted));
    assert_eq!(m.cpu.registers().r[5], 1);
}

/// Asleep, there is no instruction in progress, and a maskable interrupt
/// is taken as soon as GIE is set in SR.
#[test]
fn asleep_an_interrupt_is_taken_at_once() {
    let mut m = machine(msp430_asm!("mov #0x0400, sp\n bis #0x0018, sr\n jmp ."));
    run_steps(&mut m, 2);
    m.cpu.set_requests(maskable(0));
    assert_eq!(m.cpu.next_interrupt(), Some(0));
}

/// An interrupt wakes the CPU from each low-power mode, in 6 cycles, and
/// RETI returns to the mode in 5: LPM0 to LPM4 are CPUOFF with SCG0, SCG1
/// and OSCOFF as SLAU144K table 2-2 gives them. The interrupt keeps SCG0,
/// as section 2.3.1 says. Table 3-14 for the cycles.
#[test]
fn an_interrupt_wakes_each_low_power_mode_and_reti_returns_to_it() {
    let lpm =
        [CPUOFF, SCG0 | CPUOFF, SCG1 | CPUOFF, SCG1 | SCG0 | CPUOFF, SCG1 | SCG0 | OSCOFF | CPUOFF];
    for (n, mode) in lpm.into_iter().enumerate() {
        let mut m = machine(msp430_asm!(
            "
            mov #0x0400, sp
            bis r4, sr
            inc r5
            jmp .
        isr:
            inc r6
            reti
            .section .vectors, \"a\"
            .space 2 * 4
            .word isr
            "
        ));
        let mut r = m.cpu.registers();
        r.r[4] = mode | GIE;
        m.cpu.set_registers(r);
        assert_eq!(m.run(100), Ok(Stop::Asleep), "LPM{n}");
        m.cpu.set_requests(maskable(4));
        assert_eq!(m.step(), Ok(Stepped::Cycles(6)), "LPM{n}: the interrupt");
        assert_eq!(m.cpu.registers().sr(), mode & SCG0, "LPM{n}: SR in the routine");
        m.cpu.set_requests(Requests::default());
        assert_eq!(m.step(), Ok(Stepped::Cycles(1)), "LPM{n}: INC");
        assert_eq!(m.step(), Ok(Stepped::Cycles(5)), "LPM{n}: RETI");
        let r = m.cpu.registers();
        assert!(m.cpu.sleeping(), "LPM{n}");
        assert_eq!((r.sr(), r.r[5], r.r[6]), (mode | GIE, 0, 1), "LPM{n}");
    }
}
