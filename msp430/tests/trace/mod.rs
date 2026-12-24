//! Runs a program on GDB's MSP430 simulator, the one msp430-elf-run runs,
//! for the differential tests of the MSP430 CPU and of CPUX.
//!
//! This needs the tracer in `tools/msp430-trace`. `nix develop` sets
//! `MSP430_TRACE` to it.

use std::hash::{DefaultHasher, Hash, Hasher};
use std::path::{Path, PathBuf};
use std::process::Command;

use microsim_msp430::flag;

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

fn tracer() -> PathBuf {
    let path = match std::env::var_os("MSP430_TRACE") {
        Some(path) => PathBuf::from(path),
        None => Path::new(ROOT).join("../../tools/msp430-trace/msp430-trace"),
    };
    assert!(path.exists(), "{} not found", path.display());
    path
}

/// A record of the trace.
pub enum Record {
    /// The registers after an instruction, 20 bits each.
    Step([u32; 16]),
    /// The simulator stopped the run at the PC, with this message.
    Stop(u32, String),
}

/// A trace: its records, and RAM at the end, by address.
pub struct Trace {
    pub records: Vec<Record>,
    pub ram: Vec<(u32, u8)>,
}

/// Run a program on the simulator for at most `steps` instructions. With
/// `upper`, it has memory up to 0FFFFFh, and RAM at the end is read from
/// 10000h to 103FFh too.
pub fn trace(name: &str, elf: &[u8], steps: u32, upper: bool) -> Trace {
    // Named by its contents, as the tests of both cores, which run at once,
    // share names.
    let mut hasher = DefaultHasher::new();
    elf.hash(&mut hasher);
    let file = format!("msp430-{name}-{:016x}.elf", hasher.finish());
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(file);
    std::fs::write(&path, elf).unwrap();
    let mut command = Command::new(tracer());
    command.arg(&path).arg(steps.to_string());
    if upper {
        command.arg("upper");
    }
    let output = command.output().unwrap();
    assert!(output.status.success(), "{name}: {}", String::from_utf8_lossy(&output.stderr));
    let text = String::from_utf8(output.stdout).unwrap();
    let hex = |s: &str| u32::from_str_radix(s, 16).unwrap();
    let mut trace = Trace { records: Vec::new(), ram: Vec::new() };
    for line in text.lines() {
        let fields: Vec<&str> = line.split(' ').collect();
        match fields[0] {
            "step" => {
                let mut r = [0; 16];
                for (n, field) in fields[1..17].iter().enumerate() {
                    r[n] = hex(field);
                }
                trace.records.push(Record::Step(r));
            }
            "stop" => trace.records.push(Record::Stop(hex(fields[1]), fields[2..].join(" "))),
            "ram" => {
                let addr = hex(fields[1]);
                let bytes = fields[2..].iter().map(|byte| hex(byte) as u8);
                trace.ram.extend((addr..).zip(bytes));
            }
            _ => panic!("{name}: a record the tracer does not write: {line}"),
        }
    }
    trace
}

/// The simulator's SR as SLAU144K and SLAU445I lay it out.
///
/// The simulator keeps V in bit 7, where SLAU144K figure 3-6 has SCG1 and
/// puts V in bit 8: its arithmetic sets bit 7 on an overflow, its JGE and
/// JL test bit 7, and its RETI drops bit 8. So bit 7 of its SR is taken as
/// V, and SCG1 is not compared. The programs here set neither SCG1 nor V
/// through SR as an operand, where the two layouts cannot be matched.
pub fn simulator_sr(sr: u32) -> u32 {
    (sr & 0x7F) | if sr & 0x80 != 0 { u32::from(flag::V) } else { 0 }
}

/// An instruction for which the simulator sets some status bits otherwise
/// than the manuals.
struct Disagreement {
    /// Whether an instruction word, after any extension word, is the one.
    is: fn(u16) -> bool,
    /// The bits of SR in which they may differ.
    bits: u16,
}

/// Where the simulator disagrees with SLAU144K and SLAU445I, other than in
/// where it keeps V. The cores follow the manuals, which their own tests
/// check, and on these instructions take the simulator's registers so that
/// the runs go on together:
///
/// - SXT leaves C clear on the simulator. SLAU144K section 3.4.6.49: "C: Set if
///   result is not zero".
/// - RRC sets V on the simulator when it rotates a carry into a positive value.
///   SLAU144K's description of RRC says "V: Reset", section 3.4.6.41, as
///   SLAU445I's does, section 4.6.2.41, but its table 3-12 marks V as affected.
///   The cores follow the description until a test on hardware settles it.
/// - SUB leaves V clear on the simulator where a difference overflows, as 8115h
///   taken from 0EC4h does. SLAU144K section 3.4.6.46: "V: Set if an arithmetic
///   overflow occurs", and table 3-1. SUBC and CMP agree. So does SUBA, of
///   CPUX, which the simulator runs as SUB: 0A7CF3h taken from 4D5ECh leaves V
///   clear. SLAU445I section 4.6.4.10: "V: Set if the subtraction of a negative
///   source operand from a positive destination operand delivers a negative
///   result".
const DISAGREEMENTS: &[Disagreement] = &[
    Disagreement { is: |word| word >> 12 == 0x8, bits: flag::V },
    Disagreement { is: |word| word & 0xFFC0 == 0x1180, bits: flag::C },
    Disagreement { is: |word| word & 0xFF80 == 0x1000, bits: flag::V },
    Disagreement { is: |word| word & 0xF0B0 == 0x00B0, bits: flag::V },
];

/// Whether registers `got` and `want` differ only where the simulator
/// disagrees with the manuals on the instruction `word`.
pub fn disagreement(word: u16, got: &[u32; 16], want: &[u32; 16]) -> bool {
    let mut others = *got;
    others[2] = want[2];
    let bits = got[2] ^ want[2];
    others == *want && DISAGREEMENTS.iter().any(|d| (d.is)(word) && bits & !u32::from(d.bits) == 0)
}
