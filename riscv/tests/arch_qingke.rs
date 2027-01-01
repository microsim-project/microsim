//! The QingKe V2A core against riscv-arch-test's programs for RV32E, in the
//! test bench of `arch`.
//!
//! The configuration is in `tests/arch/qingke`, and the programs are under
//! `tests/arch/elfs/rv32e`. They are the unprivileged ones: the core's M-mode
//! is not the standard one. So they have no trap handler, and one that raises
//! an exception fails.

use std::convert::Infallible;

use microsim_core::ComponentFault;
use microsim_riscv::qingke::{Bus, Config, Cpu};
use microsim_riscv::{Answer, Cycles, Progress, Size, hazard3};

use crate::arch::{Bench, Ending, MAX_STEPS, RAM_BASE, suite_run};

impl Bus for Bench {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Infallible>, ComponentFault> {
        hazard3::Bus::fetch(self, addr)
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        hazard3::Bus::read(self, addr, size, cycle)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        hazard3::Bus::write(self, addr, size, value, cycle)
    }
}

/// Run the program `elf` on the core in the test bench.
fn run(elf: &[u8]) -> Ending {
    let mut bench = Bench::new(elf);
    let mut cpu = Cpu::new(Config { reset_vector: RAM_BASE, vectors: 16, deep_sleep: false });
    let result = 'run: {
        for _ in 0..MAX_STEPS {
            match cpu.step(&mut bench) {
                Ok(Progress::Done(_)) => {}
                Ok(Progress::Illegal { .. }) => break 'run Err("an illegal instruction".into()),
                Ok(Progress::Asleep) => break 'run Err("asleep".into()),
                Ok(Progress::Waiting(never)) => match never {},
                Err(fault) => break 'run Err(format!("{fault:?}")),
            }
            if let Some(outcome) = bench.outcome() {
                break 'run outcome;
            }
        }
        Err(format!("not done after {MAX_STEPS} instructions"))
    };
    (result, String::from_utf8_lossy(&bench.console).into_owned())
}

#[test]
fn the_e_programs_pass() {
    suite_run("rv32e/E", &[], run);
}

#[test]
fn the_zca_programs_pass() {
    suite_run("rv32e/Zca", &[], run);
}
