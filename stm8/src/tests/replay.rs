//! Accesses that wait for whoever runs the core, and the replay that
//! carries on after them.

use microsim_asm::stm8_asm;
use microsim_core::ComponentFault;
use microsim_loader::ihex_parse;

use crate::{Access, Answer, Bus, Config, Cpu, Requests, Step};

/// The first address that a [`Waits`] bus leaves to the test.
const IO: u32 = 0x5000;

/// A bus with memory everywhere below 0x30000, which leaves 0x5000 to
/// 0x50FF to the test. It counts the accesses it is asked for.
struct Waits {
    mem: Vec<u8>,
    asked: Vec<Access>,
}

impl Waits {
    fn new(hex: &str) -> Waits {
        let mut mem = vec![0; 0x3_0000];
        for segment in ihex_parse(hex).unwrap() {
            let start = segment.addr as usize;
            mem[start..start + segment.data.len()].copy_from_slice(&segment.data);
        }
        Waits { mem, asked: Vec::new() }
    }

    fn is_io(addr: u32) -> bool {
        (IO..IO + 0x100).contains(&addr)
    }
}

impl Bus for Waits {
    fn fetch(&mut self, addr: u32) -> Result<u8, ComponentFault> {
        Ok(self.mem[addr as usize])
    }

    fn read(&mut self, addr: u32) -> Result<Answer<u8>, ComponentFault> {
        if Waits::is_io(addr) {
            self.asked.push(Access::Read(addr));
            return Ok(Answer::Io);
        }
        Ok(Answer::Now(self.mem[addr as usize]))
    }

    fn write(&mut self, addr: u32, value: u8) -> Result<Answer<()>, ComponentFault> {
        if Waits::is_io(addr) {
            self.asked.push(Access::Write(addr, value));
            return Ok(Answer::Io);
        }
        self.mem[addr as usize] = value;
        Ok(Answer::Now(()))
    }
}

/// A core reset with the program, and the bus.
fn core(hex: &str) -> (Cpu, Waits) {
    let cpu = Cpu::new(Config { sp_reset: 0x03FF, vectors: 0x8000 });
    (cpu, Waits::new(hex))
}

/// A read waits in the first cycle of its instruction, and the core takes
/// the answer. PM0044 rev 3, section 5.1: the decode stage reads.
#[test]
fn a_read_waits_in_the_first_cycle() {
    let (mut cpu, mut bus) = core(stm8_asm!("nop\n ld a, 0x5000\n jra ."));
    assert_eq!(cpu.step(&mut bus), Ok(Step::Ran(1)));
    let waiting = Step::Waiting { cycle: 1, access: Access::Read(0x5000) };
    assert_eq!(cpu.step(&mut bus), Ok(waiting));
    assert_eq!(cpu.registers().pc, 0x8001, "the core is as it was while it waits");
    assert_eq!(cpu.resume(&mut bus, Ok(0x80)), Ok(Step::Ran(1)));
    let registers = cpu.registers();
    assert_eq!((registers.a, registers.cc & crate::flag::N, registers.pc), (0x80, 0x04, 0x8004));
    assert_eq!(bus.asked, [Access::Read(0x5000)]);
}

/// A write waits in the last cycle of its instruction. PM0044 rev 3,
/// section 5.1: the execution stage writes. LDW "writes the LS byte first",
/// RM0016 rev 14, section 17.3.2.
#[test]
fn a_write_waits_in_the_last_cycle() {
    let (mut cpu, mut bus) = core(stm8_asm!("ldw x, #0x1234\n ldw 0x5000, x\n jra ."));
    assert_eq!(cpu.step(&mut bus), Ok(Step::Ran(2)));
    let first = Step::Waiting { cycle: 2 + 1, access: Access::Write(0x5001, 0x34) };
    assert_eq!(cpu.step(&mut bus), Ok(first));
    let second = Step::Waiting { cycle: 2 + 1, access: Access::Write(0x5000, 0x12) };
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(second));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Step::Ran(2)));
    assert_eq!(cpu.now(), 4);
    assert_eq!(bus.asked, [Access::Write(0x5001, 0x34), Access::Write(0x5000, 0x12)]);
}

/// A replay does not ask again for an access that was answered: a
/// read-modify-write reads once and writes what it read, changed.
#[test]
fn a_replay_does_not_repeat_an_access() {
    let (mut cpu, mut bus) = core(stm8_asm!("inc 0x5000\n jra ."));
    let read = Step::Waiting { cycle: 0, access: Access::Read(0x5000) };
    assert_eq!(cpu.step(&mut bus), Ok(read));
    let write = Step::Waiting { cycle: 0, access: Access::Write(0x5000, 0x42) };
    assert_eq!(cpu.resume(&mut bus, Ok(0x41)), Ok(write));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Step::Ran(1)));
    assert_eq!(bus.asked, [Access::Read(0x5000), Access::Write(0x5000, 0x42)]);
}

/// LDW "reads the LS byte first", RM0016 rev 14, section 17.3.1, and so
/// does CPW, as an STM8S103F3 does with both.
#[test]
fn a_word_is_read_low_byte_first() {
    for hex in [stm8_asm!("ldw x, 0x5000\n jra ."), stm8_asm!("cpw x, 0x5000\n jra .")] {
        let (mut cpu, mut bus) = core(hex);
        cpu.step(&mut bus).unwrap();
        cpu.resume(&mut bus, Ok(0x34)).unwrap();
        assert_eq!(cpu.resume(&mut bus, Ok(0x12)), Ok(Step::Ran(2)));
        assert_eq!(bus.asked, [Access::Read(0x5001), Access::Read(0x5000)]);
    }
}

/// CLR reads its operand before it writes 0, as an STM8S103F3 does. PM0044
/// rev 3, section 7.4, CLR, does not say so.
#[test]
fn clr_reads_its_operand() {
    let (mut cpu, mut bus) = core(stm8_asm!("clr 0x5000\n jra ."));
    let read = Step::Waiting { cycle: 0, access: Access::Read(0x5000) };
    assert_eq!(cpu.step(&mut bus), Ok(read));
    let write = Step::Waiting { cycle: 0, access: Access::Write(0x5000, 0) };
    assert_eq!(cpu.resume(&mut bus, Ok(0x41)), Ok(write));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Step::Ran(1)));
}

/// A pointer read from a register that waits gives the address the
/// operand is read from.
#[test]
fn a_pointer_can_wait() {
    let (mut cpu, mut bus) = core(stm8_asm!("ld a, [0x5000]\n jra ."));
    bus.mem[0x0123] = 0x99;
    assert!(matches!(cpu.step(&mut bus), Ok(Step::Waiting { .. })));
    assert!(matches!(cpu.resume(&mut bus, Ok(0x23)), Ok(Step::Waiting { .. })));
    assert_eq!(cpu.resume(&mut bus, Ok(0x01)), Ok(Step::Ran(4)));
    assert_eq!(cpu.registers().a, 0x99);
}

/// An access that faults stops the instruction, and the core is as it was
/// before it.
#[test]
fn a_fault_in_an_access_leaves_the_core_as_it_was() {
    let (mut cpu, mut bus) = core(stm8_asm!("ld a, #1\n ld a, 0x5000\n jra ."));
    cpu.step(&mut bus).unwrap();
    let before = cpu.registers();
    cpu.step(&mut bus).unwrap();
    let fault = ComponentFault::BadDataAddress { addr: 0x5000 };
    assert_eq!(cpu.resume(&mut bus, Err(fault.clone())), Err(fault));
    assert_eq!((cpu.registers(), cpu.now()), (before, 1));
}

/// Taking an interrupt can wait for its pushes as an instruction does,
/// each at the last of its 9 cycles, and is not taken twice.
#[test]
fn an_interrupt_can_wait_for_its_pushes() {
    let mut cpu = Cpu::new(Config { sp_reset: 0x5008, vectors: 0x8000 });
    let mut bus = Waits::new(stm8_asm!("jra ."));
    cpu.requests_set(Requests { pending: 1, ..Requests::default() });
    let mut step = cpu.step(&mut bus);
    let mut asked = Vec::new();
    while let Ok(Step::Waiting { cycle, access }) = step {
        assert_eq!(cycle, 8);
        asked.push(access);
        step = cpu.resume(&mut bus, Ok(0));
    }
    assert_eq!(step, Ok(Step::Entered { irq: 0, cycles: 9 }));
    // PCL, PCH, PCE, YL, YH, XL, XH, A and CC, from 0x5008 down.
    let cc = 0x28;
    let bytes = [0x00, 0x80, 0x00, 0, 0, 0, 0, 0, cc];
    let expected: Vec<_> = (0..9).map(|i| Access::Write(0x5008 - i, bytes[i as usize])).collect();
    assert_eq!(asked, expected);
    assert_eq!((cpu.registers().pc, cpu.now()), (0x8008, 9));
}
