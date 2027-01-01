//! The Hazard3 core against riscv-arch-test, the RISC-V architectural
//! certification tests: self-checking programs that end by writing a pass or
//! fail status to the test bench.
//!
//! The suite is in the submodule `vendor/riscv-arch-test`. Its ACT4
//! framework builds the programs for a configuration of the core, with the
//! Sail reference model computing the results each test checks. The
//! configuration is in `tests/arch/rp2350`, and the programs it gives are
//! checked in, under `tests/arch/elfs`, so that these tests run without the
//! submodule or Sail. `tests/arch/build.sh` rebuilds them.
//! `arch_qingke` runs those for the QingKe V2A.
//!
//! The test bench has the IO registers of Hazard3's own Verilator
//! testbench, which the suite's configuration for Hazard3 uses: Wren6991/
//! Hazard3 test/sim/tb_common/include/tb_constants.h at commit ba0c83c.

use std::convert::Infallible;
use std::fs;
use std::path::{Path, PathBuf};

use microsim_core::ComponentFault;
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size;
use microsim_riscv::hazard3::{Answer, Bus, Config, Cpu, Cycles, Exclusive, Progress};

/// RAM, where the programs are linked and run.
///
/// `link.ld` and `sail.json` in the configuration agree on it.
pub const RAM_BASE: u32 = 0x8000_0000;
const RAM_SIZE: u32 = 0x0100_0000;

/// The test bench's IO registers.
const IO_BASE: u32 = 0xC000_0000;
const IO_PRINT_CHAR: u32 = 0x000;
const IO_EXIT: u32 = 0x008;
const IO_SET_SOFTIRQ: u32 = 0x010;
const IO_CLR_SOFTIRQ: u32 = 0x014;
const IO_GLOBMON_EN: u32 = 0x018;
const IO_SET_IRQ: u32 = 0x020;
const IO_CLR_IRQ: u32 = 0x030;
const IO_MTIME: u32 = 0x100;
const IO_MTIMEH: u32 = 0x104;
const IO_MTIMECMP: u32 = 0x108;
const IO_MTIMECMPH: u32 = 0x10C;

/// The granule of the test bench's global exclusive monitor: it compares
/// addresses masked to 64 bytes, as `sail.json` says.
const GRANULE: u32 = 64;

/// The most instructions a program runs before the test gives up on it.
pub const MAX_STEPS: u64 = 10_000_000;

/// RAM and the test bench's IO registers.
pub struct Bench {
    ram: Vec<u8>,
    /// What the program printed.
    pub console: Vec<u8>,
    /// The status the program wrote to IO_EXIT: 0 for a pass.
    exit: Option<u32>,
    softirq: bool,
    irq: bool,
    /// Whether the global exclusive monitor is on.
    ///
    /// Until it is, every exclusive write succeeds.
    globmon: bool,
    reservation: Option<u32>,
    /// mtime counts cycles, from `mtime_offset` past the core's.
    now: u64,
    mtime_offset: u64,
    mtimecmp: u64,
}

impl Bench {
    /// A bench with the program `elf` in RAM.
    pub fn new(elf: &[u8]) -> Self {
        let mut bench = Bench {
            ram: vec![0; RAM_SIZE as usize],
            console: Vec::new(),
            exit: None,
            softirq: false,
            irq: false,
            globmon: false,
            reservation: None,
            now: 0,
            mtime_offset: 0,
            // The timer does not fire until a program sets mtimecmp.
            mtimecmp: u64::MAX,
        };
        for segment in elf_parse(elf, EM_RISCV).unwrap() {
            let offset = Self::ram_offset(segment.addr, Size::Byte).expect("a segment outside RAM");
            bench.ram[offset..offset + segment.data.len()].copy_from_slice(&segment.data);
        }
        bench
    }

    /// How the program ended, if it has: with what it wrote to IO_EXIT.
    pub fn outcome(&self) -> Option<Result<(), String>> {
        self.exit.map(|status| match status {
            0 => Ok(()),
            _ => Err(format!("failed with status {status}")),
        })
    }

    fn mtime(&self) -> u64 {
        self.now.wrapping_add(self.mtime_offset)
    }

    /// The offset into RAM of an access of `size` at `addr`, if it is in
    /// RAM.
    fn ram_offset(addr: u32, size: Size) -> Option<usize> {
        (addr >= RAM_BASE && addr - RAM_BASE + size.bytes() <= RAM_SIZE)
            .then(|| (addr - RAM_BASE) as usize)
    }

    fn load(&self, addr: u32, size: Size) -> Option<u32> {
        let offset = Self::ram_offset(addr, size)?;
        Some(
            (0..size.bytes() as usize)
                .rev()
                .fold(0, |value, i| value << 8 | u32::from(self.ram[offset + i])),
        )
    }

    fn io_read(&self, reg: u32) -> Option<u32> {
        Some(match reg {
            IO_MTIME => self.mtime() as u32,
            IO_MTIMEH => (self.mtime() >> 32) as u32,
            IO_MTIMECMP => self.mtimecmp as u32,
            IO_MTIMECMPH => (self.mtimecmp >> 32) as u32,
            _ => return None,
        })
    }

    fn io_write(&mut self, reg: u32, value: u32) -> Option<()> {
        let low = |old: u64| old & !0xFFFF_FFFF | u64::from(value);
        let high = |old: u64| old & 0xFFFF_FFFF | u64::from(value) << 32;
        match reg {
            IO_PRINT_CHAR => self.console.push(value as u8),
            IO_EXIT => self.exit = Some(value),
            IO_SET_SOFTIRQ => self.softirq |= value & 1 != 0,
            IO_CLR_SOFTIRQ => self.softirq &= value & 1 == 0,
            IO_GLOBMON_EN => self.globmon = value & 1 != 0,
            IO_SET_IRQ => self.irq |= value & 1 != 0,
            IO_CLR_IRQ => self.irq &= value & 1 == 0,
            IO_MTIME => self.mtime_offset = low(self.mtime()).wrapping_sub(self.now),
            IO_MTIMEH => self.mtime_offset = high(self.mtime()).wrapping_sub(self.now),
            IO_MTIMECMP => self.mtimecmp = low(self.mtimecmp),
            IO_MTIMECMPH => self.mtimecmp = high(self.mtimecmp),
            _ => return None,
        }
        Some(())
    }
}

impl Bus for Bench {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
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
        let value = match addr.checked_sub(IO_BASE) {
            Some(reg) if size == Size::Word => self.io_read(reg),
            _ => self.load(addr, size),
        };
        value.map(Answer::Now).ok_or(ComponentFault::BadDataAddress { addr })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        if let Some(reg) = addr.checked_sub(IO_BASE) {
            return self
                .io_write(reg, value)
                .map(Answer::Now)
                .ok_or(ComponentFault::BadDataAddress { addr });
        }
        let offset = Self::ram_offset(addr, size).ok_or(ComponentFault::BadDataAddress { addr })?;
        for i in 0..size.bytes() as usize {
            self.ram[offset + i] = (value >> (8 * i)) as u8;
        }
        Ok(Answer::Now(()))
    }

    fn reserve(&mut self, addr: u32) -> bool {
        let granted = Self::ram_offset(addr, Size::Word).is_some();
        self.reservation = granted.then_some(addr & !(GRANULE - 1));
        granted
    }

    fn exclusive_write(&mut self, addr: u32) -> Exclusive {
        let reserved = self.reservation.take() == Some(addr & !(GRANULE - 1));
        match (Self::ram_offset(addr, Size::Word), reserved || !self.globmon) {
            (Some(_), true) => Exclusive::Succeeds,
            (Some(_), false) => Exclusive::ShotDown,
            (None, _) => Exclusive::Unsupported,
        }
    }
}

/// How a program ended if not with a pass, and what it printed.
pub type Ending = (Result<(), String>, String);

/// Run the program `elf` on the core in the test bench.
fn run(elf: &[u8]) -> Ending {
    let mut bench = Bench::new(elf);
    let config = Config {
        reset_vector: RAM_BASE,
        mtvec_reset: RAM_BASE,
        hart_id: 0,
        irqs: 52,
        power_up: None,
    };
    let mut cpu = Cpu::new(config);
    let result = 'run: {
        for _ in 0..MAX_STEPS {
            bench.now = cpu.now();
            cpu.irq_lines_set(u64::from(bench.irq));
            cpu.software_interrupt_set(bench.softirq);
            cpu.timer_interrupt_set(bench.mtime() >= bench.mtimecmp);
            match cpu.step(&mut bench) {
                // Programs run illegal instructions on purpose, to check the
                // trap. The bench lets them.
                Ok(Progress::Done(_) | Progress::Illegal { .. }) => {}
                // Only the timer wakes a core that sleeps here.
                Ok(Progress::Asleep) => match bench.mtimecmp.checked_sub(bench.mtime_offset) {
                    Some(cycle) if bench.mtimecmp != u64::MAX && cycle > cpu.now() => {
                        cpu.skip_until(cycle);
                    }
                    _ => break 'run Err("asleep, with nothing to wake the core".into()),
                },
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

/// The directory of the checked-in programs.
fn elfs() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/arch/elfs")
}

/// Run every program of the suite `suite` on the core.
fn suite(suite: &str, known: &[&str]) {
    suite_run(suite, known, run);
}

/// Run every program of the suite `suite`, such as `rv32i/I`, with `run`, and
/// fail with the list of those that did not pass, other than those in `known`,
/// which must fail.
pub fn suite_run(suite: &str, known: &[&str], run: fn(&[u8]) -> Ending) {
    let dir = elfs().join(suite);
    let mut names: Vec<_> = fs::read_dir(&dir)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", dir.display()))
        .map(|entry| entry.unwrap().file_name().into_string().unwrap())
        .filter(|name| name.ends_with(".elf"))
        .collect();
    names.sort();
    assert!(!names.is_empty(), "no programs in {}", dir.display());
    let mut failures = Vec::new();
    for name in &names {
        let stem = name.trim_end_matches(".elf");
        let elf = fs::read(dir.join(name)).unwrap();
        let (result, console) = run(&elf);
        match (result, known.contains(&stem)) {
            (Ok(()), false) | (Err(_), true) => {}
            (Ok(()), true) => failures.push(format!("{stem}: passes, but is listed as known")),
            (Err(failure), false) => failures.push(format!("{stem}: {failure}\n{console}")),
        }
    }
    assert!(failures.is_empty(), "{} of {}:\n{}", failures.len(), names.len(), failures.join("\n"));
}

/// Programs that run FENCE or FENCE.I with rs1, rd or another reserved
/// field set, and expect them to work as if the fields were zero.
///
/// RISC-V unprivileged ISA 20191213, section 2.7 and chapter 3, has base
/// implementations ignore those fields. Hazard3's hdl/rv_opcodes.vh at
/// commit 86fc4e3 decodes them as illegal, and the core does as Hazard3
/// does. No test on hardware settles it yet.
const RESERVED_FENCE_FIELDS: [&str; 2] = ["I-fence-00", "Zifencei-fence.i-00"];

#[test]
fn the_i_programs_pass() {
    suite("rv32i/I", &RESERVED_FENCE_FIELDS);
}

#[test]
fn the_m_programs_pass() {
    suite("rv32i/M", &[]);
}

#[test]
fn the_zmmul_programs_pass() {
    suite("rv32i/Zmmul", &[]);
}

#[test]
fn the_zaamo_programs_pass() {
    suite("rv32i/Zaamo", &[]);
}

#[test]
fn the_zalrsc_programs_pass() {
    suite("rv32i/Zalrsc", &[]);
}

#[test]
fn the_zba_programs_pass() {
    suite("rv32i/Zba", &[]);
}

#[test]
fn the_zbb_programs_pass() {
    suite("rv32i/Zbb", &[]);
}

#[test]
fn the_zbkb_programs_pass() {
    suite("rv32i/Zbkb", &[]);
}

#[test]
fn the_zbs_programs_pass() {
    suite("rv32i/Zbs", &[]);
}

#[test]
fn the_zca_programs_pass() {
    suite("rv32i/Zca", &[]);
}

#[test]
fn the_zcb_programs_pass() {
    suite("rv32i/Zcb", &[]);
}

#[test]
fn the_zicntr_programs_pass() {
    suite("rv32i/Zicntr", &[]);
}

#[test]
fn the_zicsr_programs_pass() {
    suite("rv32i/Zicsr", &[]);
}

#[test]
fn the_zifencei_programs_pass() {
    suite("rv32i/Zifencei", &RESERVED_FENCE_FIELDS);
}

#[test]
fn the_zihintntl_programs_pass() {
    suite("rv32i/Zihintntl", &[]);
}

#[test]
fn the_zihintpause_programs_pass() {
    suite("rv32i/Zihintpause", &[]);
}

/// A program that expects minstret to advance by two from a CSRR through the
/// MRET after it to the next CSRR.
///
/// Hazard3 counts three, as its RTL at commit 86fc4e3 does, which the
/// differential test `minstret_across_mret_runs_as_on_hazard3` runs. No test on
/// hardware settles it yet.
const MINSTRET_ACROSS_MRET: [&str; 1] = ["Sm_Zicntr-00"];

/// Programs that read mip.MEIP in the external interrupt's handler, and
/// expect it set.
///
/// With Xh3irq, entry to the handler raises MEICONTEXT.PREEMPT above the
/// interrupt's priority, so mip.MEIP reads 0 there. Sail does not model
/// Xh3irq. RP2350 datasheet f6dffdf503a8, section 3.8.6.1.5 and table
/// 405.
const MEIP_IN_THE_HANDLER: [&str; 8] = [
    "Interrupts_Sm_enable_M-00",
    "Interrupts_Sm_enable_U-00",
    "Interrupts_Sm_priority_mie_M-00",
    "Interrupts_Sm_priority_mie_U-00",
    "Interrupts_Sm_priority_mip_M-00",
    "Interrupts_Sm_priority_mip_U-00",
    "Interrupts_Sm_trigger_M-00",
    "Interrupts_Sm_trigger_U-00",
];

/// Programs that wait in U-mode with WFI for an interrupt that mstatus.MIE
/// leaves disabled.
///
/// RISC-V privileged ISA 20211203, section 3.1.6.1, enables all M-mode
/// interrupts in U-mode whatever mstatus.MIE says, and Sail does so. On the
/// RP2350, erratum RP2350-E7 has U-mode take interrupts only with
/// mstatus.MIE set, and the core does as the RP2350 does, so the program
/// waits forever. RP2350 datasheet f6dffdf503a8, erratum RP2350-E7.
const MIE_IN_U_MODE: [&str; 1] = ["Interrupts_Sm_wfi_U-00"];

/// Programs that count the instructions retired across an ECALL from U-mode.
///
/// Sail does not count an instruction that raises an exception. Hazard3's
/// hdl/hazard3_csr.v at commit 86fc4e3 counts ECALL as retired, and also
/// the instruction a trap squashes in stage 2, and the core does as
/// Hazard3 does. The differential tests check both against Hazard3's RTL.
/// No test on hardware settles it yet.
const RETIRED_ACROSS_TRAPS: [&str; 1] = ["U_Zicntr-00"];

/// Programs that check the PMP against the standard's, where the RP2350's
/// differs.
///
/// All of them read or write the configuration of regions 8 to 10, which
/// the RP2350 hardwires and the RISC-V privileged ISA 20211203, section
/// 3.7, and Sail, with 8 usable regions, have read as 0. Those that check
/// permissions also follow the standard's order of the R, W and X bits,
/// where erratum RP2350-E6 swaps R and X, and PMP_Zaamo_cfg_wr-00 makes an
/// AMO the PMP refuses, which locks Hazard3 at commit 86fc4e3 up. The core
/// does as the RP2350 does. RP2350 datasheet f6dffdf503a8, section 3.8.8.1
/// and erratum RP2350-E6.
const RP2350_PMP: [&str; 26] = [
    "PMP_Sm_cfg_A_all-00",
    "PMP_Sm_cfg_L_modify_napot-00",
    "PMP_Sm_cfg_L_modify_off-00",
    "PMP_Sm_cfg_XWR_all-01-00",
    "PMP_Sm_cfg_XWR_all-02-00",
    "PMP_Sm_cfg_XWR_all-03-00",
    "PMP_Sm_cfg_XWR_all-04-00",
    "PMP_Sm_grain-00",
    "PMP_Sm_grain_check-00",
    "PMP_Sm_napot_legal_lxwr-01-00",
    "PMP_Sm_napot_legal_lxwr-02-00",
    "PMP_Sm_pmpcfg_walk_01-00",
    "PMP_Sm_pmpcfg_walk_02-00",
    "PMP_Sm_pmpcfg_walk_03-00",
    "PMP_Sm_pmpcfg_walk_04-00",
    "PMP_Sm_pmpcfg_walk_05-00",
    "PMP_Sm_priority-00",
    "PMP_U_cfg_XWR-00",
    "PMP_U_cfg_XWR_unlocked-00",
    "PMP_U_napot_legal_lxwr-01-00",
    "PMP_U_napot_legal_lxwr-02-00",
    "PMP_Zaamo_cfg_wr-00",
    "PMP_Zalrsc_cfg_wr-00",
    "PMP_Zca_legal_lwrx-00",
    "PMP_Zca_misaligned_napot-00",
    "PMP_Zca_zcb_legal_lxwr-00",
];

#[test]
fn the_sm_programs_pass() {
    suite("priv/Sm", &MINSTRET_ACROSS_MRET);
}

#[test]
fn the_exceptions_programs_pass() {
    suite("priv/Exceptions", &[]);
}

#[test]
fn the_interrupts_programs_pass() {
    suite("priv/Interrupts", &[&MEIP_IN_THE_HANDLER[..], &MIE_IN_U_MODE].concat());
}

#[test]
fn the_u_programs_pass() {
    suite("priv/U", &RETIRED_ACROSS_TRAPS);
}

#[test]
fn the_pmp_programs_pass() {
    suite("priv/PMP", &RP2350_PMP);
}
