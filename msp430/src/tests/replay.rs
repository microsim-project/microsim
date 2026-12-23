//! Accesses that wait for whoever runs the core, and the replay that
//! carries on after them.

use microsim_asm::msp430_asm;
use microsim_core::ComponentFault;
use microsim_loader::{EM_MSP430, parse_elf};

use crate::{Access, Answer, Bus, Cpu, Requests, Step, Width};

/// The addresses that a [`Waits`] bus leaves to the test: those of the
/// peripherals, 0h to 01FFh.
const IO: u32 = 0x0200;

/// A bus with memory everywhere but 0h to 01FFh, which it leaves to the
/// test. It records the accesses it is asked for.
struct Waits {
    mem: Vec<u8>,
    asked: Vec<Access>,
}

impl Bus for Waits {
    fn fetch(&mut self, addr: u32) -> Result<Option<u16>, ComponentFault> {
        let at = addr as usize;
        Ok(Some(u16::from_le_bytes([self.mem[at], self.mem[at + 1]])))
    }

    fn read(&mut self, addr: u32, width: Width) -> Result<Answer<u16>, ComponentFault> {
        if addr < IO {
            self.asked.push(Access::Read(addr, width));
            return Ok(Answer::Io);
        }
        let at = addr as usize;
        Ok(Answer::Now(match width {
            Width::Byte => u16::from(self.mem[at]),
            Width::Word => u16::from_le_bytes([self.mem[at], self.mem[at + 1]]),
        }))
    }

    fn write(&mut self, addr: u32, width: Width, value: u16) -> Result<Answer<()>, ComponentFault> {
        if addr < IO {
            self.asked.push(Access::Write(addr, width, value));
            return Ok(Answer::Io);
        }
        let at = addr as usize;
        let bytes = value.to_le_bytes();
        match width {
            Width::Byte => self.mem[at] = bytes[0],
            Width::Word => self.mem[at..at + 2].copy_from_slice(&bytes),
        }
        Ok(Answer::Now(()))
    }
}

/// A core that has started the program, and its bus.
fn core(elf: &[u8]) -> (Cpu, Waits) {
    let mut mem = vec![0xFF; 0x1_0000];
    for segment in parse_elf(elf, EM_MSP430).unwrap() {
        let start = segment.addr as usize;
        mem[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    let mut bus = Waits { mem, asked: Vec::new() };
    let mut cpu = Cpu::new();
    assert_eq!(cpu.step(&mut bus), Ok(Step::Started(4)));
    (cpu, bus)
}

/// A read waits in the first cycle of its instruction, and the core takes
/// the answer. The core is as it was while it waits.
#[test]
fn a_read_waits_in_the_first_cycle() {
    let (mut cpu, mut bus) = core(msp430_asm!("mov &0x0120, r5\n jmp ."));
    let waiting = Step::Waiting { cycle: 4, access: Access::Read(0x0120, Width::Word) };
    assert_eq!(cpu.step(&mut bus), Ok(waiting));
    assert_eq!(cpu.registers().pc(), 0xC000);
    assert_eq!(cpu.resume(&mut bus, Ok(0xBEEF)), Ok(Step::Ran(3)));
    assert_eq!(cpu.registers().r[5], 0xBEEF);
    assert_eq!(cpu.registers().pc(), 0xC004);
    assert_eq!(cpu.now(), 7);
    assert_eq!(bus.asked, [Access::Read(0x0120, Width::Word)]);
}

/// A write waits in the last cycle of its instruction.
#[test]
fn a_write_waits_in_the_last_cycle() {
    let (mut cpu, mut bus) = core(msp430_asm!("mov.b #0x5a, &0x0021\n jmp ."));
    let access = Access::Write(0x0021, Width::Byte, 0x5A);
    assert_eq!(cpu.step(&mut bus), Ok(Step::Waiting { cycle: 4 + 4, access }));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Step::Ran(5)));
    assert_eq!(bus.asked, [access]);
}

/// A read-modify-write waits for its read, then for its write, and is asked
/// for each once: the replay takes the read from what it came to.
#[test]
fn a_read_modify_write_waits_twice() {
    let (mut cpu, mut bus) = core(msp430_asm!("bis.b #0x41, &0x0022\n jmp ."));
    let read = Access::Read(0x0022, Width::Byte);
    assert_eq!(cpu.step(&mut bus), Ok(Step::Waiting { cycle: 4, access: read }));
    let write = Access::Write(0x0022, Width::Byte, 0x43);
    assert_eq!(cpu.resume(&mut bus, Ok(0x02)), Ok(Step::Waiting { cycle: 4 + 4, access: write }));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Step::Ran(5)));
    assert_eq!(bus.asked, [read, write]);
}

/// An autoincrement happens once, however often the instruction is
/// replayed.
#[test]
fn a_replay_increments_once() {
    let (mut cpu, mut bus) =
        core(msp430_asm!("mov #0x0300, r4\n mov #0x0124, r6\n mov @r4+, 0(r6)\n jmp ."));
    cpu.step(&mut bus).unwrap();
    cpu.step(&mut bus).unwrap();
    assert!(matches!(cpu.step(&mut bus), Ok(Step::Waiting { .. })));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Step::Ran(5)));
    assert_eq!(cpu.registers().r[4], 0x0302);
}

/// A fault in place of the answer stops the instruction, and the core is
/// as it was before it.
#[test]
fn a_fault_for_an_answer_leaves_the_core_as_it_was() {
    let (mut cpu, mut bus) = core(msp430_asm!("mov &0x0120, r5\n jmp ."));
    let before = cpu.registers();
    cpu.step(&mut bus).unwrap();
    let fault = ComponentFault::Unmodelled { what: "the register" };
    assert_eq!(cpu.resume(&mut bus, Err(fault.clone())), Err(fault));
    assert_eq!(cpu.registers(), before);
}

/// Taking an interrupt whose stack is left to the test waits too, and
/// reports the vector once it is done.
#[test]
fn an_interrupt_waits_for_its_stack() {
    let (mut cpu, mut bus) = core(msp430_asm!("mov #0x0100, sp\n eint\n nop\n jmp ."));
    for _ in 0..3 {
        cpu.step(&mut bus).unwrap();
    }
    cpu.set_requests(Requests { maskable: 1 << 3, nonmaskable: 0 });
    assert!(matches!(
        cpu.step(&mut bus),
        Ok(Step::Waiting { access: Access::Write(0x00FE, ..), .. })
    ));
    assert!(matches!(
        cpu.resume(&mut bus, Ok(0)),
        Ok(Step::Waiting { access: Access::Write(0x00FC, ..), .. })
    ));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Step::Entered { vector: 3, cycles: 6 }));
}

/// A reset while a step waits for its access, as when the access resets the
/// chip, abandons the step: the core starts again from the reset vector,
/// and time keeps counting.
#[test]
fn a_reset_abandons_a_step_that_waits() {
    let (mut cpu, mut bus) = core(msp430_asm!("mov r4, &0x0120\n jmp ."));
    assert!(matches!(cpu.step(&mut bus), Ok(Step::Waiting { .. })));
    cpu.reset();
    assert_eq!(cpu.step(&mut bus), Ok(Step::Started(4)));
    assert_eq!(cpu.registers().pc(), 0xC000);
    assert_eq!(cpu.now(), 8);
}
