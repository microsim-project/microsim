//! Tests of SDMMC1 on a whole STM32U545, with a card on its pins that answers
//! as the test tells it.
//!
//! The pins have AF12 (DS14216 rev 5 table 28). MSIK is the kernel clock, at 4
//! MHz, and SDMMC_CK runs at 2 MHz. `second` has SDMMC2 on an STM32U585.
//! Sections and tables without another document are those of RM0456 rev 7.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};

use microsim_core::Fault;
use microsim_core::sim::net::Level;
use microsim_core::sim::{TaskCx, Time};

use super::*;
use crate::octospi::tests::{READER, chip, chip_with, what};
use crate::rcc::u5::tests::pass;
use crate::stm32u545::Standalone;

mod clocks;
mod commands;
mod idma;
mod receive;
mod registers;
mod sdio;
mod second;
mod send;

/// Tables 6 and 186.
const SDMMC1: u32 = 0x420C_8000;
const DLYBSD1: u32 = 0x420C_8400;
const IRQ: u32 = 78;
const GPIOA: u32 = 0x4202_0000;
const RCC: u32 = 0x4602_0C00;
/// RCC_AHB2ENR1 with SDMMC1EN (section 11.8.31).
const AHB2ENR1: u32 = 0x8C;
const SDMMC1EN: u32 = 1 << 27;
const SRAM: u32 = 0x2000_1000;

/// A cycle of SDMMC_CK.
const CYCLE: Time = Time::from_ns(500);

/// A level on the data lines for each cycle: which it drives, and to what.
type Lanes = Option<(u8, u8)>;

/// What the card does after a command, whose end bit it has at an edge E.
#[derive(Clone, Default)]
struct Reply {
    /// CMD from the edge E + 1 on.
    cmd: Vec<Option<bool>>,
    /// The data lines from there on.
    data: Vec<Lanes>,
}

/// What the card says to a block that it has received: its CRC status, and how
/// many cycles it is busy.
#[derive(Clone, Copy)]
struct Verdict {
    status: Option<u8>,
    busy: usize,
}

const GOOD: Verdict = Verdict { status: Some(0b010), busy: 0 };

#[derive(Default)]
struct Card {
    /// The commands that it has received, all 48 bits.
    commands: Vec<u64>,
    replies: VecDeque<Reply>,
    /// How many bytes the blocks have that it receives, or 0 for none, on how
    /// many lines.
    block: usize,
    lines: usize,
    received: Vec<Vec<u8>>,
    verdicts: VecDeque<Verdict>,
    cmd_out: VecDeque<Option<bool>>,
    data_out: VecDeque<Lanes>,
}

/// What a line has to be driven to for `level`.
fn drive(level: Option<bool>) -> Drive {
    match level {
        None => Drive::HighZ,
        Some(true) => Drive::High,
        Some(false) => Drive::Low,
    }
}

/// The card: it samples at the rising edges of SDMMC_CK, and changes its
/// outputs at the falling ones.
async fn card(cx: TaskCx, ck: NetId, lines: [(NetId, DriverId); 9], card: Arc<Mutex<Card>>) {
    let is_high = |net| cx.level(net) == Level::High;
    let mut command = (0u64, 0);
    let mut block: Vec<u8> = Vec::new();
    let mut is_receiving = false;
    // Whether it drives CMD and the data lines in this cycle.
    let mut drives = (false, false);
    let mut last = cx.level(ck);
    loop {
        cx.changed(ck).await;
        let level = cx.level(ck);
        if level == std::mem::replace(&mut last, level) {
            continue;
        }
        let mut card = card.lock().unwrap();
        if level == Level::Low {
            let cmd = card.cmd_out.pop_front().flatten();
            cx.drive(lines[0].1, drive(cmd));
            let lanes = card.data_out.pop_front().flatten();
            drives = (cmd.is_some(), lanes.is_some());
            for (line, &(_, driver)) in lines[1..].iter().enumerate() {
                let of_line = lanes.filter(|lanes| lanes.0 >> line & 1 != 0);
                cx.drive(driver, drive(of_line.map(|lanes| lanes.1 >> line & 1 != 0)));
            }
            continue;
        }
        let cmd = is_high(lines[0].0);
        if card.cmd_out.is_empty() && !drives.0 && (command.1 > 0 || !cmd) {
            command = (command.0 << 1 | u64::from(cmd), command.1 + 1);
            if command.1 == 48 {
                card.commands.push(std::mem::take(&mut command).0);
                let reply = card.replies.pop_front().unwrap_or_default();
                card.cmd_out.extend(reply.cmd);
                card.data_out.extend(reply.data);
            }
        }
        if card.block == 0 || !card.data_out.is_empty() || drives.1 {
            continue;
        }
        let bits = (0..card.lines)
            .fold(0, |bits, line| bits | u8::from(is_high(lines[line + 1].0)) << line);
        if is_receiving {
            block.push(bits);
        }
        is_receiving |= bits & 1 == 0;
        let cycles = card.block * 8 / card.lines;
        if block.len() == cycles + 17 {
            is_receiving = false;
            let all = u8::MAX >> (8 - card.lines);
            let sent = std::mem::take(&mut block);
            assert_eq!(sent[cycles..], crc_lanes(&sent[..cycles], all), "the CRC");
            let bytes = bytes_of(&sent[..cycles], card.lines);
            card.received.push(bytes);
            let verdict = card.verdicts.pop_front().unwrap_or(GOOD);
            card.data_out.extend(verdict_lanes(verdict));
        }
    }
}

/// The CRC status and the busy signal of a block, two cycles after it.
fn verdict_lanes(Verdict { status, busy }: Verdict) -> Vec<Lanes> {
    let mut lanes = vec![None; 2];
    if let Some(status) = status {
        let bits = [0, status >> 2, status >> 1, status, 1];
        lanes.extend(bits.map(|bit| Some((1, bit & 1))));
    }
    lanes.extend(vec![Some((1, 0)); busy]);
    lanes
}

/// The CRC16 and the end bits after `lanes`, worked out by long division over
/// each line.
fn crc_lanes(lanes: &[u8], all: u8) -> Vec<u8> {
    let mut crc = [0u8; 17];
    for line in 0..8 {
        let bits = lanes.iter().map(|lanes| u32::from(lanes >> line & 1));
        let rest = bits.chain([0; 16]).fold(0u32, |rest, bit| {
            let rest = rest << 1 | bit;
            if rest >> 16 != 0 { rest ^ 0x1_1021 } else { rest }
        });
        (0..16).for_each(|index| crc[index] |= ((rest >> (15 - index) & 1) as u8) << line);
    }
    crc[16] = 0xFF;
    crc.map(|bits| bits & all).to_vec()
}

fn lanes_of(bytes: &[u8], lines: usize) -> Vec<u8> {
    let split = |byte: &u8| {
        let byte = *byte;
        (0..8 / lines).rev().map(move |n| byte >> (n * lines) & (u8::MAX >> (8 - lines)))
    };
    bytes.iter().flat_map(split).collect()
}

fn bytes_of(lanes: &[u8], lines: usize) -> Vec<u8> {
    let join =
        |lanes: &[u8]| lanes.iter().fold(0u32, |byte, bits| byte << lines | u32::from(*bits));
    lanes.chunks(8 / lines).map(|lanes| join(lanes) as u8).collect()
}

/// A block as the card sends it, `after` cycles later than it could.
fn block_of(bytes: &[u8], lines: usize, after: usize) -> Vec<Lanes> {
    let all = u8::MAX >> (8 - lines);
    let data = lanes_of(bytes, lines);
    let crc = crc_lanes(&data, all);
    let drives = [vec![0], data, crc].concat().into_iter().map(|bits| Some((all, bits)));
    vec![None; after].into_iter().chain(drives).collect()
}

/// The CRC7 of the bytes, by long division.
fn crc7(bytes: &[u8]) -> u8 {
    let bits = bytes.iter().flat_map(|byte| (0..8).rev().map(move |n| u32::from(byte >> n & 1)));
    bits.chain([0; 7]).fold(0u32, |rest, bit| {
        let rest = rest << 1 | bit;
        if rest >> 7 != 0 { rest ^ 0b1000_1001 } else { rest }
    }) as u8
}

fn bits_of(bytes: &[u8]) -> Vec<Option<bool>> {
    bytes.iter().flat_map(|byte| (0..8).rev().map(move |n| Some(byte >> n & 1 != 0))).collect()
}

/// A short response two cycles after the command, the least that a card takes.
fn short(index: u8, argument: u32) -> Reply {
    let mut bytes = vec![index];
    bytes.extend(argument.to_be_bytes());
    bytes.push(crc7(&bytes) << 1 | 1);
    Reply { cmd: [vec![None; 2], bits_of(&bytes)].concat(), data: Vec::new() }
}

impl Reply {
    /// The same with `data` on the data lines from the edge E + 1 on.
    fn with(self, data: Vec<Lanes>) -> Reply {
        Reply { data, ..self }
    }

    /// The cycle in which the response ends.
    fn end(&self) -> usize {
        self.cmd.len()
    }
}

/// Where an SDMMC is, and its interrupt.
struct Place {
    base: u32,
    /// Its bit in RCC_AHB2ENR1.
    enable: u32,
    irq: u32,
    /// The pads of SDMMC_CK, CMD and D0 to D7, with AF12 but for the last ones
    /// of SDMMC2.
    pads: [(&'static str, u32); 10],
}

const FIRST: Place = Place {
    base: SDMMC1,
    enable: SDMMC1EN,
    irq: IRQ,
    pads: [
        ("PC12", 12),
        ("PD2", 12),
        ("PC8", 12),
        ("PC9", 12),
        ("PC10", 12),
        ("PC11", 12),
        ("PB8", 12),
        ("PC0", 12),
        ("PC6", 12),
        ("PC7", 12),
    ],
};

struct Bench {
    mcu: Standalone,
    place: Place,
    card: Arc<Mutex<Card>>,
    ck: NetId,
    cmd: NetId,
    data: [NetId; 8],
    pulls: Vec<DriverId>,
}

/// The board as after a reset, with SDMMC1 clocked and on its pins.
fn bare() -> Bench {
    bare_of(chip(READER))
}

/// The same of the chip `mcu`.
fn bare_of(mcu: Standalone) -> Bench {
    bare_at(mcu, FIRST)
}

/// The same with the card on the SDMMC at `place`.
fn bare_at(mut mcu: Standalone, place: Place) -> Bench {
    let [ck, cmd, data @ ..] = place.pads.map(|(pad, _)| mcu.pad(pad).unwrap());
    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let j1 = sim.component_add("J1", Some("card"));
    sim.rails_set(j1, rails);
    let nets = [cmd, data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]];
    let mut build = sim.build(j1);
    let lines = nets.map(|net| (net, build.driver_add(net, INTERNAL)));
    let pulls = nets.map(|net| build.driver_add(net, INTERNAL)).to_vec();
    let state = Arc::new(Mutex::new(Card { lines: 1, ..Card::default() }));
    let shared = state.clone();
    build.spawn(move |cx| card(cx, ck, lines, shared));
    pulls.iter().for_each(|&pull| sim.drive(pull, Drive::PullUp));
    let mut b = Bench { mcu, place, card: state, ck, cmd, data, pulls };
    // MSIK as ICLK (section 11.8.46).
    b.poke(RCC + 0xE0, 0b11 << 26).or(RCC + AHB2ENR1, 0b1111).clocked(true);
    for (pad, af) in b.place.pads {
        let port = GPIOA + 0x400 * u32::from(pad.as_bytes()[1] - b'A');
        let pin: u32 = pad[2..].parse().unwrap();
        let (afr, shift) = (port + 0x20 + pin / 8 * 4, pin % 8 * 4);
        let value = b.peek(afr) & !(0xF << shift) | af << shift;
        b.poke(afr, value);
        let value = b.peek(port) & !(0b11 << (2 * pin)) | 0b10 << (2 * pin);
        b.poke(port, value);
    }
    b
}

/// The board with SDMMC1 on, past its first 74 cycles.
fn bench() -> Bench {
    bench_with(0)
}

/// The same with `clkcr` in SDMMC_CLKCR, and the card on as many lines.
fn bench_with(clkcr: u32) -> Bench {
    bench_of(chip(READER), clkcr)
}

/// The same of the chip `mcu`.
fn bench_of(mcu: Standalone, clkcr: u32) -> Bench {
    bare_of(mcu).started(clkcr)
}

impl Bench {
    /// Switch the SDMMC on with `clkcr`, and pass its first 74 cycles.
    fn started(self, clkcr: u32) -> Bench {
        let mut b = self;
        b.card().lines = match clkcr & WIDBUS {
            0 => 1,
            WIDE_4 => 4,
            _ => 8,
        };
        b.set(reg::CLKCR, clkcr | 1).set(reg::POWER, POWER_ON).pass(Time::from_us(40));
        b
    }
}

/// The words of `bytes`, the last one padded.
fn words(bytes: &[u8]) -> Vec<u32> {
    let word = |bytes: &[u8]| bytes.iter().rev().fold(0, |word, &byte| word << 8 | u32::from(byte));
    bytes.chunks(4).map(word).collect()
}

fn counted(count: usize) -> Vec<u8> {
    (0..count).map(|index| ((index * 7) ^ (index >> 8) ^ 0x5A) as u8).collect()
}

impl Bench {
    fn card(&self) -> MutexGuard<'_, Card> {
        self.card.lock().unwrap()
    }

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

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.mcu.write(self.place.base + offset, Size::Word, value).unwrap();
        self
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.peek(self.place.base + offset)
    }

    /// Have RCC clock the SDMMC, or not.
    fn clocked(&mut self, is_on: bool) -> &mut Self {
        let enable = self.place.enable;
        let enables = self.peek(RCC + AHB2ENR1) & !enable;
        self.poke(RCC + AHB2ENR1, if is_on { enables | enable } else { enables })
    }

    /// What the model refuses in writing `value` to a register.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        what(self.mcu.write(self.place.base + offset, Size::Word, value).unwrap_err())
    }

    fn pass(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    fn cycles(&mut self, count: u64) -> &mut Self {
        self.pass(CYCLE * count)
    }

    #[track_caller]
    fn stops(&mut self, time: Time) -> Fault {
        let until = self.mcu.sim.now() + time;
        self.mcu.advance_to(until).unwrap_err()
    }

    fn star(&mut self) -> u32 {
        self.get(reg::STAR)
    }

    /// Wait until SDMMC_STAR has one of `flags`, and return it.
    #[track_caller]
    fn until(&mut self, flags: u32) -> u32 {
        for _ in 0..40_000 {
            let star = self.star();
            if star & flags != 0 {
                return star;
            }
            self.pass(Time::from_ns(250));
        }
        panic!("SDMMC_STAR is {:#x}", self.star());
    }

    /// Send a command to which the card has `reply`.
    fn command(&mut self, cmdr: u32, reply: Reply) -> &mut Self {
        self.card().replies.push_back(reply);
        self.set(reg::CMDR, cmdr | CPSMEN)
    }

    /// Prepare a transfer of `bytes` in SDMMC_DCTRL's `dctrl`, with a timeout
    /// of 100 cycles.
    fn transfer(&mut self, bytes: u32, dctrl: u32) -> &mut Self {
        self.set(reg::DTIMER, 100).set(reg::DLENR, bytes).set(reg::DCTRL, dctrl)
    }

    /// Read `count` words from the FIFO as they come.
    #[track_caller]
    fn take(&mut self, count: usize) -> Vec<u32> {
        let mut words = Vec::new();
        for _ in 0..100_000 {
            if words.len() == count {
                return words;
            }
            if self.star() & (RXFIFOE | DPSMACT) == DPSMACT {
                words.push(self.get(reg::FIFOR));
            } else {
                self.pass(Time::from_ns(250));
            }
        }
        panic!("only {words:x?}");
    }

    /// Write `words` to the FIFO as it has room.
    #[track_caller]
    fn give(&mut self, words: &[u32]) -> &mut Self {
        for &word in words {
            while self.star() & TXFIFOF != 0 {
                self.pass(Time::from_ns(250));
            }
            self.set(reg::FIFOR, word);
        }
        self
    }

    fn now(&self) -> Time {
        self.mcu.sim.now()
    }

    /// When SDMMC_CK rose after `from`.
    fn rises(&self, from: Time) -> Vec<Time> {
        let history = self.mcu.nets().history(self.ck).iter();
        history.filter(|edge| edge.0 > from && edge.1 == Level::High).map(|edge| edge.0).collect()
    }

    /// The levels of `net` at the edges of SDMMC_CK after `from`.
    fn sampled(&self, net: NetId, from: Time) -> Vec<Level> {
        self.rises(from).iter().map(|&at| self.mcu.nets().level_at(net, at)).collect()
    }

    fn interrupt(&mut self) -> bool {
        self.pass(Time::from_us(1));
        self.mcu.chip.io.interrupts(self.mcu.cycles()).contains(self.place.irq)
    }

    #[track_caller]
    fn clean(&self) {
        assert!(self.mcu.sim.findings().is_empty(), "{:?}", self.mcu.sim.findings());
    }
}
