//! Tests of the FSMC on a whole STM32U585: RM0456 rev 7 chapter 27.
//!
//! The core carries out the accesses that the test lists for [`RUNNER`], and
//! the test reads and writes registers as a debugger would. HCLK runs at 4 MHz,
//! as after a reset.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::rcc::u5::tests::pass;
use crate::stm32u585::{Config, Param, Standalone, device};

mod control;
mod fifo;
mod memories;
mod nand;
mod synchronous;
mod waves;

/// RM0456 rev 7 table 6.
const FMC: u32 = 0x420D_0400;
const GPIOB: u32 = 0x4202_0400;
const GPIOD: u32 = 0x4202_0C00;
const GPIOE: u32 = 0x4202_1000;
const GPIOF: u32 = 0x4202_1400;
const GPIOG: u32 = 0x4202_1800;
/// RCC_AHB2ENR1, RCC_AHB2ENR2 and RCC_AHB3ENR (sections 11.8.31 to 11.8.33).
const AHB2ENR1: u32 = 0x4602_0C8C;
const AHB2ENR2: u32 = 0x4602_0C90;
const AHB3ENR: u32 = 0x4602_0C94;
const FSMCEN: u32 = 1 << 0;
const PWREN: u32 = 1 << 2;
/// PWR_SVMCR, section 10.10.5.
const PWR_SVMCR: u32 = 0x4602_0810;
const IO2SV: u32 = 1 << 29;

/// The pads of each signal, DS13086 rev 10 table 28, with AF12. A24 and A25
/// have none on a UFBGA169.
const ADDRESS: [&str; 24] = [
    "PF0", "PF1", "PF2", "PF3", "PF4", "PF5", "PF12", "PF13", "PF14", "PF15", "PG0", "PG1", "PG2",
    "PG3", "PG4", "PG5", "PD11", "PD12", "PD13", "PE3", "PE4", "PE5", "PE6", "PE2",
];
const DATA: [&str; 16] = [
    "PD14", "PD15", "PD0", "PD1", "PE7", "PE8", "PE9", "PE10", "PE11", "PE12", "PE13", "PE14",
    "PE15", "PD8", "PD9", "PD10",
];
const NE: [&str; 4] = ["PD7", "PG9", "PG10", "PG12"];
const NBL: [&str; 2] = ["PE0", "PE1"];
const NOE: &str = "PD4";
const NWE: &str = "PD5";
const NWAIT: &str = "PD6";
const NL: &str = "PB7";
const CLK: &str = "PD3";
const INT: &str = "PG7";
/// NCE, CLE and ALE are on the pads of NE1, A16 and A17.
const NCE: &str = NE[0];
const CLE: &str = ADDRESS[16];
const ALE: &str = ADDRESS[17];

/// A period of HCLK.
const CYCLE: Time = Time::from_ns(250);
const HALF: Time = Time::from_ns(125);
const QUARTER: Time = Time::from_ps(62_500);

/// The mailbox of [`RUNNER`] in SRAM1: the count of accesses, and from 16 bytes
/// on the kind, the address and the value of each.
const MAILBOX: u32 = 0x2000_0800;

/// Carries out the accesses in the mailbox when the count is set, and clears it
/// then.
const RUNNER: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r7, =0x20000800
    1:
        ldr r0, [r7]
        cmp r0, #0
        beq 1b
        add r1, r7, #0x10
    2:
        ldr r3, [r1]
        ldr r4, [r1, #4]
        ldr r5, [r1, #8]
        tbb [pc, r3]
    3:
        .byte (10f - 3b) / 2, (11f - 3b) / 2, (12f - 3b) / 2
        .byte (13f - 3b) / 2, (14f - 3b) / 2, (15f - 3b) / 2
        .byte (16f - 3b) / 2, 0
    10:
        ldrb r5, [r4]
        b 4f
    11:
        ldrh r5, [r4]
        b 4f
    12:
        ldr r5, [r4]
        b 4f
    13:
        strb r5, [r4]
        b 4f
    14:
        strh r5, [r4]
        b 4f
    15:
        str r5, [r4]
        b 4f
    16:
        wfi
    4:
        str r5, [r1, #8]
        adds r1, #12
        subs r0, #1
        bne 2b
        str r0, [r7]
        b 1b
    "
);

/// An access of the core.
#[derive(Clone, Copy)]
enum Op {
    Read(Size, u32),
    Write(Size, u32, u32),
    Sleep,
}

use Op::{Read, Write};

struct Bench {
    mcu: Standalone,
    /// Drivers of the test on D0 to D15 and NWAIT.
    data: [DriverId; 16],
    nwait: DriverId,
    /// What the test drives while NOE is low.
    answer: Option<u16>,
    /// How many findings it has seen.
    seen: usize,
}

/// FMC_BCRx of a memory of `kind`, of 16 bits, that can be written.
const fn bcr(kind: u32) -> u32 {
    FMCEN | WREN | BIT_7 | FACCEN | 1 << 4 | kind << 2 | MBKEN
}

/// FMC_BTRx or FMC_BWTRx: ADDSET, ADDHLD, DATAST, DATAHLD and BUSTURN. The
/// reserved bits of FMC_BWTRx are at 1.
const fn times(phases: [u32; 4], busturn: u32) -> u32 {
    let [addset, addhld, datast, datahld] = phases;
    addset | addhld << 4 | datast << 8 | busturn << 16 | BWTR_RESERVED | datahld << 30
}

/// The configuration of a STM32U585 of `revision`.
fn config(revision: &str) -> Config {
    Config::new(device()).revision(revision).unwrap().params(Param::Typical).skip_start_up()
}

/// The chip with [`RUNNER`], the FSMC clocked and its signals on the pins.
fn bench() -> Bench {
    board(config("U"))
}

fn board(config: Config) -> Bench {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(RUNNER, EM_ARM).unwrap()).unwrap();
    let nets = DATA.map(|pad| mcu.pad(pad).unwrap());
    let wait = mcu.pad(NWAIT).unwrap();
    let rails = mcu.rails;
    let mut part = mcu.sim.component_build("bench", None).on(rails);
    let data = nets.map(|net| part.driver_add(net, INTERNAL));
    let nwait = part.driver_add(wait, INTERNAL);
    drop(part);
    let mut b = Bench { mcu, data, nwait, answer: None, seen: 0 };
    b.or(AHB2ENR1, 0b111_1111).or(AHB3ENR, PWREN).or(AHB2ENR2, FSMCEN).or(PWR_SVMCR, IO2SV);
    let pads = ADDRESS.into_iter().chain(DATA).chain(NE).chain(NBL);
    for pad in pads.chain([NOE, NWE, NWAIT, NL, CLK, INT]) {
        b.pin_start(pad);
    }
    b.pass(CYCLE);
    b
}

impl Bench {
    fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn peek(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn or(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.peek(addr);
        self.poke(addr, value | bits)
    }

    fn field(&mut self, addr: u32, mask: u32, value: u32) {
        let old = self.peek(addr);
        self.poke(addr, old & !mask | value);
    }

    /// Put a pad at AF12.
    fn pin_start(&mut self, pad: &str) {
        let port = match &pad[1..2] {
            "B" => GPIOB,
            "D" => GPIOD,
            "E" => GPIOE,
            "F" => GPIOF,
            _ => GPIOG,
        };
        let pin: u32 = pad[2..].parse().unwrap();
        let shift = pin % 8 * 4;
        self.field(port + 0x20 + pin / 8 * 4, 0xF << shift, 12 << shift);
        self.field(port + 0x0C, 0b11 << (2 * pin), 0);
        self.field(port, 0b11 << (2 * pin), 0b10 << (2 * pin));
    }

    /// Set a bank, from 1, up.
    fn bank(&mut self, bank: u32, bcr: u32, btr: u32, bwtr: u32) -> &mut Self {
        let at = FMC + 8 * (bank - 1);
        self.poke(at + reg::BTR1, btr).poke(at + reg::BWTR1, bwtr).poke(at + reg::BCR1, bcr)
    }

    fn pass(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    fn now(&self) -> Time {
        self.mcu.sim.now()
    }

    fn net(&self, pad: &str) -> NetId {
        self.mcu.pad(pad).unwrap()
    }

    fn ops_write(&mut self, ops: &[Op]) {
        for (index, &op) in (0..).zip(ops) {
            let (kind, addr, value) = match op {
                Read(size, addr) => (size.bytes() / 2, addr, 0),
                Write(size, addr, value) => (3 + size.bytes() / 2, addr, value),
                Op::Sleep => (6, 0, 0),
            };
            let at = MAILBOX + 16 + 12 * index;
            self.poke(at, kind).poke(at + 4, addr).poke(at + 8, value);
        }
        self.poke(MAILBOX, ops.len() as u32);
    }

    /// Have the core carry out `ops`, and return what the reads gave.
    #[track_caller]
    fn run(&mut self, ops: &[Op]) -> Vec<u32> {
        self.ops_write(ops);
        while self.peek(MAILBOX) != 0 {
            self.step();
        }
        // The writes that are still in the FIFO.
        for _ in 0..4 * 60 {
            self.step();
        }
        (0..).zip(ops).map(|(index, _)| self.peek(MAILBOX + 24 + 12 * index)).collect()
    }

    /// Let a quarter of a cycle pass, and act as a memory on D0 to D15.
    fn step(&mut self) {
        self.pass(QUARTER);
        self.answer_drive();
    }

    /// Drive D0 to D15 if NOE is low.
    fn answer_drive(&mut self) {
        let Some(answer) = self.answer else { return };
        let noe = self.net(NOE);
        let reads = self.mcu.nets().level(noe) == Level::Low;
        for (bit, driver) in self.data.into_iter().enumerate() {
            let drive = match (reads, answer >> bit & 1 != 0) {
                (false, _) => Drive::HighZ,
                (true, true) => Drive::High,
                (true, false) => Drive::Low,
            };
            self.mcu.sim.drive(driver, drive);
        }
    }

    /// The fault that stops the core at `op`.
    fn stops(&mut self, op: Op) -> String {
        self.ops_write(&[op]);
        let until = self.now() + Time::from_us(500);
        self.mcu.advance_to(until).unwrap_err().to_string()
    }

    /// What the findings are, and by what, since the last call.
    fn findings(&mut self) -> Vec<(FindingKind, &'static str)> {
        let findings = self.mcu.sim.findings();
        let from = std::mem::replace(&mut self.seen, findings.len());
        findings[from..].iter().map(|finding| (finding.kind, finding.by)).collect()
    }

    /// The first time after `from` at which NE of `bank` or NBL0 falls.
    fn start(&self, bank: usize, from: Time) -> Time {
        let falls = [NE[bank - 1], NBL[0], NBL[1]].map(|pad| {
            let edges = self.mcu.nets().history(self.net(pad)).iter();
            edges.copied().find(|&(time, level)| time > from && level == Level::Low)
        });
        falls.into_iter().flatten().map(|edge| edge.0).min().expect("an access")
    }

    /// The level of a pad in each of `cycles` cycles from `from`.
    fn wave(&self, pad: &str, from: Time, cycles: u64) -> String {
        let net = self.net(pad);
        (0..cycles).map(|cycle| self.letter(net, from + CYCLE * cycle + HALF)).collect()
    }

    fn letter(&self, net: NetId, time: Time) -> char {
        match self.mcu.nets().level_at(net, time) {
            Level::Low => '0',
            Level::High => '1',
            Level::Floating => 'z',
            Level::Unknown => '?',
            Level::Conflict => 'x',
        }
    }

    /// What `pads` have in each cycle, as a number, or `z` or `?`.
    fn bus(&self, pads: &[&str], from: Time, cycles: u64) -> String {
        let at = |cycle| {
            let time = from + CYCLE * cycle + HALF;
            let letters: Vec<_> = pads.iter().map(|pad| self.letter(self.net(pad), time)).collect();
            if letters.iter().all(|&letter| letter == 'z') {
                return "z".to_owned();
            }
            if letters.iter().any(|letter| !"01".contains(*letter)) {
                return "?".to_owned();
            }
            let bits = letters.iter().enumerate();
            let value =
                bits.fold(0, |value, (bit, &letter)| value | u32::from(letter == '1') << bit);
            format!("{value:x}")
        };
        (0..cycles).map(at).collect::<Vec<_>>().join(" ")
    }
}
