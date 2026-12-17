//! The core against SingleStepTests' wdc65c02 set: for each opcode, 10,000
//! instructions with the registers and memory before and after, and every
//! bus cycle.
//!
//! SingleStepTests is a witness, not hardware: its README says the
//! implementation that made it "conforms to all available documentation"
//! and "passes all other published test sets". Where it disagrees with the
//! W65C02S datasheet, [`DISAGREEMENTS`] says why.
//!
//! The set is in the submodule `vendor/SingleStepTests-65x02`, which needs
//! `git submodule update --init vendor/SingleStepTests-65x02`.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use microsim_core::ComponentFault;
use microsim_wdc::{Answer, Bus, Cpu, Inputs, Registers, Step};
use serde::Deserialize;

/// Opcodes the set and the core disagree on, and why.
const DISAGREEMENTS: &[(u8, &str)] = &[(
    0x5C,
    "the W65C02S datasheet of 2022-04-08, table 7-1, gives the reserved opcode 5C eight cycles, \
     and SingleStepTests four. The core follows the datasheet",
)];

#[derive(Deserialize)]
struct Test {
    name: String,
    initial: State,
    #[serde(rename = "final")]
    after: State,
    cycles: Vec<(u16, u8, String)>,
}

#[derive(Deserialize)]
struct State {
    pc: u16,
    s: u8,
    a: u8,
    x: u8,
    y: u8,
    p: u8,
    ram: Vec<(u16, u8)>,
}

/// All 64 KiB as RAM, recording every bus cycle.
struct Ram {
    memory: Vec<u8>,
    cycles: Vec<(u16, u8, &'static str)>,
}

impl Bus for Ram {
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        let value = self.memory[usize::from(addr)];
        self.cycles.push((addr, value, "read"));
        Ok(Answer::Now(value))
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        self.memory[usize::from(addr)] = value;
        self.cycles.push((addr, value, "write"));
        Ok(Answer::Now(()))
    }

    fn inputs(&mut self, _: u64) -> Inputs {
        Inputs::default()
    }
}

/// What is wrong with the core's run of `test`, if anything.
fn check(test: &Test) -> Option<String> {
    let initial = &test.initial;
    let mut ram = Ram { memory: vec![0; 0x10000], cycles: Vec::new() };
    for &(addr, value) in &initial.ram {
        ram.memory[usize::from(addr)] = value;
    }
    let registers = Registers {
        a: initial.a,
        x: initial.x,
        y: initial.y,
        s: initial.s,
        p: initial.p,
        pc: initial.pc,
    };
    let mut cpu = Cpu::with_registers(registers);
    let step = match cpu.step(&mut ram) {
        Ok(step) => step,
        Err(fault) => return Some(format!("faulted: {fault}")),
    };
    let cycles = match step {
        Step::Ran(cycles) | Step::Reserved { cycles, .. } => cycles,
        step => return Some(format!("stepped to {step:?}")),
    };
    let expected: Vec<(u16, u8, &str)> =
        test.cycles.iter().map(|(addr, value, kind)| (*addr, *value, kind.as_str())).collect();
    if ram.cycles != expected {
        return Some(format!("bus cycles {:x?}, expected {expected:x?}", ram.cycles));
    }
    if cycles as usize != expected.len() {
        return Some(format!("{cycles} cycles counted for {} on the bus", expected.len()));
    }
    let after = &test.after;
    // P has no bits 5 and 4 of its own: they are only in the byte it
    // pushes. The core reads them as 1.
    let want = Registers {
        a: after.a,
        x: after.x,
        y: after.y,
        s: after.s,
        p: after.p | 0x30,
        pc: after.pc,
    };
    if cpu.registers() != want {
        return Some(format!("registers {:x?}, expected {want:x?}", cpu.registers()));
    }
    for &(addr, value) in &after.ram {
        if ram.memory[usize::from(addr)] != value {
            return Some(format!(
                "memory at {addr:#06x} is {:#04x}, expected {value:#04x}",
                ram.memory[usize::from(addr)]
            ));
        }
    }
    None
}

fn set() -> PathBuf {
    let dir =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../vendor/SingleStepTests-65x02/wdc65c02/v1");
    assert!(
        dir.join("a9.json").exists(),
        "no SingleStepTests in {}: fetch them with `git submodule update --init \
         vendor/SingleStepTests-65x02`",
        dir.display()
    );
    dir
}

/// Each opcode's first failure, by opcode, and how many of its tests
/// failed.
fn failures(opcodes: &[u8]) -> (usize, BTreeMap<u8, (usize, String)>) {
    let dir = set();
    let mut failures = BTreeMap::new();
    let mut ran = 0;
    for &opcode in opcodes {
        let text = fs::read_to_string(dir.join(format!("{opcode:02x}.json"))).unwrap();
        // STP and WAI have no tests, and an empty file.
        if text.trim().is_empty() {
            continue;
        }
        let tests: Vec<Test> = serde_json::from_str(&text).unwrap();
        ran += tests.len();
        let mut failed = 0;
        let mut first = None;
        for test in &tests {
            if let Some(why) = check(test) {
                failed += 1;
                first.get_or_insert_with(|| format!("{}: {why}", test.name));
            }
        }
        if let Some(first) = first {
            failures.insert(opcode, (failed, first));
        }
    }
    (ran, failures)
}

#[test]
#[ignore = "needs the SingleStepTests submodule"]
#[expect(clippy::print_stderr, reason = "names the known disagreements to whoever runs the test")]
fn every_opcode_agrees_with_single_step_tests() {
    let opcodes: Vec<u8> = (0..=255).collect();
    let mut found = BTreeMap::new();
    let mut ran = 0;
    std::thread::scope(|scope| {
        let workers: Vec<_> =
            opcodes.chunks(16).map(|chunk| scope.spawn(|| failures(chunk))).collect();
        for worker in workers {
            let (count, failures) = worker.join().unwrap();
            ran += count;
            found.extend(failures);
        }
    });
    // Every opcode but STP and WAI has 10,000 tests.
    assert_eq!(ran, 254 * 10_000, "tests run");
    let mut report = String::new();
    for (opcode, (failed, first)) in &found {
        if let Some((_, why)) = DISAGREEMENTS.iter().find(|(known, _)| known == opcode) {
            eprintln!("{opcode:02x}: a known disagreement: {why}");
            continue;
        }
        report += &format!("{opcode:02x}: {failed} failed, the first {first}\n");
    }
    assert!(report.is_empty(), "disagreements with SingleStepTests:\n{report}");
    for (opcode, _) in DISAGREEMENTS {
        assert!(found.contains_key(opcode), "{opcode:02x} is listed as a disagreement, but agrees");
    }
}
