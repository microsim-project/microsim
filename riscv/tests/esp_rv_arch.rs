//! The ESP-RISC-V CPU against riscv-arch-test, with the programs of the
//! extensions it has from those built for the RP2350's Hazard3: see
//! `tests/arch.rs`.
//!
//! The programs start by setting up CSRs that the Hazard3 has and this core
//! does not. The test bench goes on past the access then. What the programs
//! check is the results of the instructions, and a program that missed the CSR
//! would fail. The programs for Zicsr are left out, as they read instret, which
//! this core does not have.

use std::convert::Infallible;
use std::fs;
use std::path::Path;

use microsim_core::ComponentFault;
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::esp_rv::{Bus, Config, Cpu};
use microsim_riscv::{Answer, Cycles, Progress, Size};

/// RAM, where the programs are linked and run.
const RAM_BASE: u32 = 0x8000_0000;
const RAM_SIZE: usize = 0x0100_0000;

/// The RAM at address 0, where mtvec points after reset. The programs put their
/// entry to the handler there, as the core does not take the address they want.
const VECTORS_SIZE: usize = 0x400;

/// The test bench's IO registers that the programs use.
const IO_PRINT_CHAR: u32 = 0xC000_0000;
const IO_EXIT: u32 = 0xC000_0008;
const IO_GLOBMON_EN: u32 = 0xC000_0018;
const IO_MTIMECMP: u32 = 0xC000_0108;
const IO_MTIMECMPH: u32 = 0xC000_010C;

/// How the programs open all memory to U-mode, `csrrwi zero, pmpcfg0, 0x1F`:
/// one region with NAPOT, which is larger than the 1 GB that this core
/// supports.
const PMP_OPEN_NAPOT: u32 = 0x3A0F_D073;

/// The same with TOR, `csrrwi zero, pmpcfg0, 0x0F`, which this core supports.
const PMP_OPEN_TOR: u32 = 0x3A07_D073;

/// The most instructions a program runs before the test gives up on it.
const MAX_STEPS: u64 = 10_000_000;

/// RAM and the test bench's IO registers.
struct Bench {
    ram: Vec<u8>,
    vectors: Vec<u8>,
    console: Vec<u8>,
    /// The status the program wrote to IO_EXIT: 0 for a pass.
    exit: Option<u32>,
}

impl Bench {
    fn place(&mut self, addr: u32, len: usize) -> Option<&mut [u8]> {
        let (memory, start) = match addr.checked_sub(RAM_BASE) {
            Some(start) => (&mut self.ram, start as usize),
            None => (&mut self.vectors, addr as usize),
        };
        memory.get_mut(start..start + len)
    }

    fn load(&mut self, addr: u32, size: Size) -> Option<u32> {
        let bytes = self.place(addr, size.bytes() as usize)?;
        Some(bytes.iter().rev().fold(0, |value, byte| value << 8 | u32::from(*byte)))
    }

    fn store(&mut self, addr: u32, bytes: &[u8]) -> Option<()> {
        self.place(addr, bytes.len())?.copy_from_slice(bytes);
        Some(())
    }
}

impl Bus for Bench {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Infallible>, ComponentFault> {
        self.load(addr, Size::Half)
            .map(|half| Answer::Now(half as u16))
            .ok_or(ComponentFault::BadProgramAddress { word_addr: addr })
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        _: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        self.load(addr, size).map(Answer::Now).ok_or(ComponentFault::BadDataAddress { addr })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        match addr {
            IO_PRINT_CHAR => self.console.push(value as u8),
            IO_EXIT => self.exit = Some(value),
            // There are no exclusive accesses to monitor, and no timer.
            IO_GLOBMON_EN | IO_MTIMECMP | IO_MTIMECMPH => {}
            _ => {
                let bytes = value.to_le_bytes();
                self.store(addr, &bytes[..size.bytes() as usize])
                    .ok_or(ComponentFault::BadDataAddress { addr })?;
            }
        }
        Ok(Answer::Now(()))
    }
}

/// Run the program `elf`, and say how it ended if not with a pass.
fn run(elf: &[u8]) -> Result<(), String> {
    let (ram, vectors) = (vec![0; RAM_SIZE], vec![0; VECTORS_SIZE]);
    let mut bench = Bench { ram, vectors, console: Vec::new(), exit: None };
    for mut segment in elf_parse(elf, EM_RISCV).unwrap() {
        for op in segment.data.as_chunks_mut::<4>().0 {
            if *op == PMP_OPEN_NAPOT.to_le_bytes() {
                op.copy_from_slice(&PMP_OPEN_TOR.to_le_bytes());
            }
        }
        bench.store(segment.addr, &segment.data).expect("a segment outside RAM");
    }
    let mut cpu = Cpu::new(Config { reset_vector: RAM_BASE });
    for _ in 0..MAX_STEPS {
        match cpu.step(&mut bench) {
            Ok(Progress::Done(_)) | Err(ComponentFault::Unpredictable { .. }) => {}
            other => return Err(format!("{other:?} at {:#010x}", cpu.pc)),
        }
        match bench.exit {
            Some(0) => return Ok(()),
            Some(status) => {
                let console = String::from_utf8_lossy(&bench.console);
                return Err(format!("failed with status {status}\n{console}"));
            }
            None => {}
        }
    }
    Err(format!("not done after {MAX_STEPS} instructions"))
}

/// Run every program of the suite `suite`, such as `I`.
fn suite(suite: &str) {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/arch/elfs/rv32i").join(suite);
    let mut failures = Vec::new();
    let mut count = 0;
    for entry in fs::read_dir(&dir).unwrap() {
        let path = entry.unwrap().path();
        count += 1;
        if let Err(failure) = run(&fs::read(&path).unwrap()) {
            failures.push(format!("{}: {failure}", path.display()));
        }
    }
    assert!(count > 0, "no programs in {}", dir.display());
    assert!(failures.is_empty(), "{} of {count}:\n{}", failures.len(), failures.join("\n"));
}

#[test]
fn the_i_programs_pass() {
    suite("I");
}

#[test]
fn the_m_programs_pass() {
    suite("M");
}

#[test]
fn the_c_programs_pass() {
    suite("Zca");
}

#[test]
fn the_zifencei_programs_pass() {
    suite("Zifencei");
}
