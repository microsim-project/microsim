//! The core against Klaus Dormann's functional tests: programs that test
//! every instruction and addressing mode and then trap, with `jmp *`, at
//! the address of either success or the check that failed.
//!
//! The tests are in the submodule `vendor/6502_65C02_functional_tests`,
//! which needs `git submodule update --init
//! vendor/6502_65C02_functional_tests`. They are GPL-3.0, so this
//! repository only reads them, from the binaries the submodule has, which
//! its listings next to them describe.

use std::fs;
use std::path::Path;

use microsim_core::ComponentFault;
use microsim_wdc::{Answer, Bus, Cpu, Inputs, Registers, Step};

/// All 64 KiB as RAM.
struct Ram(Vec<u8>);

impl Bus for Ram {
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        Ok(Answer::Now(self.0[usize::from(addr)]))
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        self.0[usize::from(addr)] = value;
        Ok(Answer::Now(()))
    }

    fn inputs(&mut self, _: u64) -> Inputs {
        Inputs::default()
    }
}

/// Run the binary `name` from 0x0400 until it traps, and return where.
fn trap(name: &str) -> u16 {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../vendor/6502_65C02_functional_tests/bin_files")
        .join(name);
    let image = fs::read(&path).unwrap_or_else(|e| {
        panic!(
            "cannot read {}: {e}. Fetch it with `git submodule update --init \
             vendor/6502_65C02_functional_tests`",
            path.display()
        )
    });
    let mut ram = Ram(image);
    // The test sets S and the flags itself. The registers are defined here
    // only so that the core takes them as set.
    let mut cpu =
        Cpu::with_registers(Registers { s: 0xFF, p: 0x04, pc: 0x0400, ..Registers::default() });
    loop {
        let pc = cpu.registers().pc;
        match cpu.step(&mut ram) {
            Ok(Step::Ran(_) | Step::Reserved { .. }) => {}
            other => panic!("at {pc:#06x}: {other:?}"),
        }
        if cpu.registers().pc == pc {
            return pc;
        }
    }
}

/// The NMOS 6502's instructions, all of which the W65C02S has. The
/// listing, `6502_functional_test.lst`, has the success trap at 0x3469.
#[test]
#[ignore = "needs the functional tests' submodule"]
fn the_6502_functional_test_succeeds() {
    assert_eq!(trap("6502_functional_test.bin"), 0x3469);
}

/// The 65C02's additions, WDC's and Rockwell's bit instructions included,
/// and the reserved opcodes as NOPs of their lengths. The listing,
/// `65C02_extended_opcodes_test.lst`, has the success trap at 0x24F1.
#[test]
#[ignore = "needs the functional tests' submodule"]
fn the_65c02_extended_opcodes_test_succeeds() {
    assert_eq!(trap("65C02_extended_opcodes_test.bin"), 0x24F1);
}
