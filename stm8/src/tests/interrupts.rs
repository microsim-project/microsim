//! Interrupts, WFI and HALT, and the activation level.
//!
//! The programs start with the vectors of reset, TRAP, TLI, IRQ 1 and
//! IRQ 2, at 0x8000, 0x8004, 0x8008, 0x800C and 0x8010.

use microsim_asm::stm8_asm;
use microsim_core::ComponentFault;

use super::{machine, ram};
use crate::bare::Stop;
use crate::flag::{C, I0, I1};
use crate::{Requests, Sleep, Step};

/// The top of the bare machine's stack.
const TOP: u32 = 0x17FF;

/// The I1 and I0 bits of levels 1, 2 and 3. RM0016 rev 14, table 8.
const LEVEL1: u8 = 0b01;
const LEVEL2: u8 = 0b00;
const LEVEL3: u8 = 0b11;

/// Requests with `pending` and the priorities in `levels`, the others at
/// level 3 as after reset.
fn requests(pending: u32, levels: &[(u32, u8)]) -> Requests {
    let mut requests = Requests { pending, ..Requests::default() };
    for &(irq, bits) in levels {
        let (byte, shift) = (irq as usize / 4, 2 * (irq % 4));
        requests.priorities[byte] = requests.priorities[byte] & !(0b11 << shift) | bits << shift;
    }
    requests
}

/// The I1 and I0 bits of CC.
fn level(cc: u8) -> u8 {
    u8::from(cc & I1 != 0) << 1 | u8::from(cc & I0 != 0)
}

/// The nine bytes of a context on the stack, from the top down: PCL, PCH,
/// PCE, YL, YH, XL, XH, A and CC.
fn context(machine: &crate::bare::Machine, top: u32) -> Vec<u8> {
    (0..9).map(|i| ram(machine, top - i)).collect()
}

/// After reset CC is at level 3, which masks every maskable interrupt,
/// and RIM unmasks them. RM0016 rev 14, sections 6.2.2 and 6.7.
#[test]
fn an_interrupt_waits_until_its_level_is_higher() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int irq1\n\
         start: nop\n rim\n jra .\n irq1: jra ."
    );
    let mut machine = machine(hex);
    machine.cpu.set_requests(requests(1 << 1, &[(1, LEVEL1)]));
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Ran(2)), "INT");
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Ran(1)), "NOP");
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Ran(1)), "RIM");
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Entered { irq: 1, cycles: 9 }));
    assert_eq!(machine.cpu.registers().pc, 0x800C);
}

/// Taking an interrupt pushes PCL, PCH, PCE, YL, YH, XL, XH, A and CC in 9
/// cycles, sets I1 and I0 to the interrupt's priority, and goes to its
/// vector. PM0044 rev 3, section 3.2, and RM0016 rev 14, section 6.2.
#[test]
fn an_interrupt_saves_the_context() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int irq1\n\
         start: ldw x, #0x1234\n ldw y, #0x5678\n ld a, #0x1A\n rim\n scf\n jra .\n\
         irq1: jra ."
    );
    let mut machine = machine(hex);
    machine.run(super::MAX_STEPS).unwrap();
    let main = machine.cpu.registers();
    machine.cpu.set_requests(requests(1 << 1, &[(1, LEVEL1)]));
    assert_eq!(machine.step(), Ok(9));
    let registers = machine.cpu.registers();
    // The PC of the JRA, at 0x8010 + 11, which runs again after IRET.
    let cc = I1 | C;
    assert_eq!(context(&machine, TOP), [0x1B, 0x80, 0x00, 0x78, 0x56, 0x34, 0x12, 0x1A, cc]);
    assert_eq!((registers.pc, u32::from(registers.sp)), (0x800C, TOP - 9));
    assert_eq!((level(registers.cc), registers.cc & C), (LEVEL1, C));
    assert_eq!((registers.a, registers.x, registers.y), (main.a, main.x, main.y));
}

/// IRET restores the context, I1 and I0 with it. PM0044 rev 3, section
/// 7.4, IRET.
#[test]
fn iret_returns_from_an_interrupt() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int irq1\n\
         start: ld a, #0x1A\n rim\n jra .\n irq1: clr a\n iret"
    );
    let mut machine = machine(hex);
    machine.run(super::MAX_STEPS).unwrap();
    let main = machine.cpu.registers();
    machine.cpu.set_requests(requests(1 << 1, &[(1, LEVEL1)]));
    machine.step().unwrap();
    machine.cpu.set_requests(Requests::default());
    machine.run(super::MAX_STEPS).unwrap();
    assert_eq!(machine.cpu.registers(), main);
}

/// Of the pending interrupts, the one with the highest software priority
/// is taken. RM0016 rev 14, section 6.2.1.
#[test]
fn the_highest_software_priority_goes_first() {
    let mut machine = machine(stm8_asm!("rim\n jra ."));
    machine.step().unwrap();
    machine.cpu.set_requests(requests(0b110, &[(1, LEVEL1), (2, LEVEL2)]));
    assert_eq!(machine.cpu.next_interrupt(), Some(2));
    machine.cpu.set_requests(requests(0b110, &[(1, LEVEL3), (2, LEVEL2)]));
    assert_eq!(machine.cpu.next_interrupt(), Some(1));
}

/// Of those with the same software priority, the one with the lowest
/// IRQ number has the highest hardware priority and is taken. RM0016 rev
/// 14, sections 6.2.1 and 6.5.
#[test]
fn the_lowest_irq_goes_first_at_the_same_priority() {
    let mut machine = machine(stm8_asm!("rim\n jra ."));
    machine.step().unwrap();
    let pending = 1 << 7 | 1 << 12 | 1 << 29;
    machine.cpu.set_requests(requests(pending, &[]));
    assert_eq!(machine.cpu.next_interrupt(), Some(7));
}

/// Each IRQ's priority is in two bits of ITC_SPRx, four IRQs to a
/// register, from bits 1:0 up. RM0016 rev 14, section 6.9.2.
#[test]
fn priorities_are_in_two_bits_each() {
    let mut machine = machine(stm8_asm!("rim\n jra ."));
    machine.step().unwrap();
    // IRQ 4 is in bits 1:0 of ITC_SPR2, and IRQ 5 in bits 3:2.
    let mut priorities = [0xFF; 8];
    priorities[1] = 0b1111_0001;
    let requests = Requests { pending: 1 << 4 | 1 << 5, priorities };
    machine.cpu.set_requests(requests);
    assert_eq!(machine.cpu.next_interrupt(), Some(5));
}

/// An interrupt with a higher priority than the handler's interrupts
/// it, and one with the same priority waits. RM0016 rev 14, section
/// 6.5.2.
#[test]
fn interrupts_nest_by_priority() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int irq1\n int irq2\n\
         start: rim\n jra .\n irq1: jra .\n irq2: jra ."
    );
    let mut machine = machine(hex);
    machine.run(super::MAX_STEPS).unwrap();
    machine.cpu.set_requests(requests(1 << 1, &[(1, LEVEL1), (2, LEVEL1)]));
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Entered { irq: 1, cycles: 9 }));
    machine.step().unwrap();
    machine.cpu.set_requests(requests(1 << 2, &[(1, LEVEL1), (2, LEVEL1)]));
    assert_eq!(machine.cpu.next_interrupt(), None, "the same level");
    machine.cpu.set_requests(requests(1 << 2, &[(1, LEVEL1), (2, LEVEL2)]));
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Entered { irq: 2, cycles: 9 }));
    assert_eq!(level(machine.cpu.registers().cc), LEVEL2);
    assert_eq!(ram(&machine, TOP - 9 - 8), I0, "CC at level 1 is saved");
}

/// TLI cannot be masked, and its handler runs at level 3. RM0016 rev 14,
/// section 6.2.2.
#[test]
fn tli_cannot_be_masked() {
    let hex = stm8_asm!("int start\n int start\n int tli\n start: sim\n jra .\n tli: jra .");
    let mut machine = machine(hex);
    machine.run(super::MAX_STEPS).unwrap();
    machine.cpu.set_requests(requests(1, &[(0, LEVEL1)]));
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Entered { irq: 0, cycles: 9 }));
    let registers = machine.cpu.registers();
    assert_eq!((registers.pc, level(registers.cc)), (0x8008, LEVEL3));
}

/// Requests for IRQs above 29, which have no vector, are ignored. RM0016
/// rev 14, table 10.
#[test]
fn there_are_30_irqs() {
    let mut machine = machine(stm8_asm!("rim\n jra ."));
    machine.step().unwrap();
    machine.cpu.set_requests(requests(0xC000_0000, &[]));
    assert_eq!(machine.cpu.next_interrupt(), None);
}

/// Reset forgets the requests, as it resets the ITC's registers. RM0016
/// rev 14, section 6.9.2.
#[test]
fn reset_forgets_the_requests() {
    let mut machine = machine(stm8_asm!("rim\n jra ."));
    machine.cpu.set_requests(requests(1 << 1, &[(1, LEVEL1)]));
    machine.reset();
    machine.step().unwrap();
    assert_eq!(machine.cpu.next_interrupt(), None);
}

/// WFI sets level 0, saves the context, and sleeps, in 10 cycles. PM0044
/// rev 3, section 3.2 and section 7.4, WFI.
#[test]
fn wfi_saves_the_context_and_sleeps() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int irq1\n\
         start: ld a, #0x1A\n wfi\n jra .\n irq1: jra ."
    );
    let mut machine = machine(hex);
    machine.step().unwrap();
    machine.step().unwrap();
    assert_eq!(machine.step(), Ok(10));
    assert_eq!(machine.cpu.sleeping(), Some(Sleep::Wait));
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Asleep));
    // The PC after WFI, at 0x8010 + 3.
    let cc = I1;
    assert_eq!(context(&machine, TOP), [0x13, 0x80, 0x00, 0, 0, 0, 0, 0x1A, cc]);
    assert_eq!(machine.run(super::MAX_STEPS), Ok(Stop::Asleep));
}

/// HALT does as WFI, and the chip stops the oscillator. PM0044 rev 3,
/// section 7.4, HALT.
#[test]
fn halt_saves_the_context_and_sleeps() {
    let mut machine = machine(stm8_asm!("sim\n halt\n jra ."));
    machine.step().unwrap();
    assert_eq!(machine.step(), Ok(10));
    assert_eq!(machine.cpu.sleeping(), Some(Sleep::Halt));
    assert_eq!(level(machine.cpu.registers().cc), 0b10, "level 0");
    assert_eq!(u32::from(machine.cpu.registers().sp), TOP - 9);
}

/// An interrupt wakes the core without saving the context again, as WFI
/// did that, and IRET with AL clear returns after the WFI. PM0044 rev 3,
/// section 3.2, and RM0016 rev 14, section 1.3.3.
#[test]
fn an_interrupt_wakes_the_core_from_wfi() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int irq1\n\
         start: ld a, #0x1A\n wfi\n ld a, #0x2B\n jra .\n irq1: clr a\n iret"
    );
    let mut machine = machine(hex);
    assert_eq!(machine.run(super::MAX_STEPS), Ok(Stop::Asleep));
    machine.cpu.set_requests(requests(1 << 1, &[(1, LEVEL1)]));
    assert_eq!(machine.cpu.step(&mut machine.mem), Ok(Step::Entered { irq: 1, cycles: 0 }));
    let registers = machine.cpu.registers();
    assert_eq!(machine.cpu.sleeping(), None);
    assert_eq!((u32::from(registers.sp), level(registers.cc)), (TOP - 9, LEVEL1));
    machine.cpu.set_requests(Requests::default());
    assert_eq!(machine.run(super::MAX_STEPS), Ok(Stop::Halted));
    let registers = machine.cpu.registers();
    assert_eq!((registers.a, u32::from(registers.sp), registers.pc), (0x2B, TOP, 0x8015));
}

/// With AL set, IRET from the interrupt that woke the core goes back to
/// sleep, and leaves the context on the stack. RM0016 rev 14, sections
/// 1.3.3 and 6.4.
#[test]
fn iret_goes_back_to_sleep_with_al_set() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int irq1\n\
         start: ld a, #0x1A\n wfi\n jra .\n irq1: inc 0x10\n iret"
    );
    let mut machine = machine(hex);
    machine.cpu.set_al(true);
    machine.run(super::MAX_STEPS).unwrap();
    let saved = context(&machine, TOP);
    for wakes in 1..=2 {
        machine.cpu.set_requests(requests(1 << 1, &[(1, LEVEL1)]));
        machine.step().unwrap();
        machine.cpu.set_requests(Requests::default());
        assert_eq!(machine.run(super::MAX_STEPS), Ok(Stop::Asleep));
        assert_eq!(ram(&machine, 0x10), wakes);
        let registers = machine.cpu.registers();
        assert_eq!((u32::from(registers.sp), level(registers.cc)), (TOP - 9, 0b10));
        assert_eq!(context(&machine, TOP), saved);
    }
}

/// Neither PM0044 nor RM0016 says what IRET does with AL set from an
/// interrupt that did not wake the core, so that is a fault.
#[test]
fn iret_with_al_set_from_another_interrupt_is_unsupported() {
    let hex =
        stm8_asm!("int start\n int start\n int start\n int irq1\n start: rim\n jra .\n irq1: iret");
    let mut machine = machine(hex);
    machine.cpu.set_al(true);
    machine.run(super::MAX_STEPS).unwrap();
    machine.cpu.set_requests(requests(1 << 1, &[(1, LEVEL1)]));
    machine.step().unwrap();
    machine.step().unwrap();
    assert!(matches!(machine.step(), Err(ComponentFault::Unsupported { .. })), "IRET");
}
