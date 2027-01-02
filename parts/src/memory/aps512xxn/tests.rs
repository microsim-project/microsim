//! Tests cite AP Memory's APS512XXN-OBRx datasheet, revision 1.3, by section,
//! table and figure. Those of the APS6408L have what both do in common.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{
    APS512XXN_OBR_BE, APS512XXN_OBR_BG, APS512XXN_OBRX_BE, APS512XXN_OBRX_BG, Pins, Psram, Refresh,
    SIZE, STANDARD, Timing, add,
};
use crate::description::testing::Bench;

const READ: u8 = 0x00;
const READ_LINEAR: u8 = 0x20;
const WRITE: u8 = 0x80;
const WRITE_LINEAR: u8 = 0xA0;
const REGISTER_READ: u8 = 0x40;
const REGISTER_WRITE: u8 = 0xC0;
const GLOBAL_RESET: u8 = 0xFF;

/// MR8 after a reset, and its bit for 16 lines: tables 19 and 20.
const MR8: u8 = 0b101;
const X16: u8 = 1 << 6;
const RBX: u8 = 1 << 3;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// What the controller drives before an edge of CLK, on the lower and the upper
/// eight lines: a byte, and DQS/DM.
#[derive(Clone, Copy, Debug, Default)]
struct Driven {
    bytes: [Option<u8>; 2],
    masks: [Option<bool>; 2],
}

/// The bytes that came with an edge of the strobes.
type Word = [Option<u8>; 2];

/// One APS512XXN and a controller.
struct Rig {
    sim: Sim,
    psram: Psram,
    pins: Pins,
    ce: DriverId,
    clk: DriverId,
    adq: [DriverId; 16],
    dqs: [DriverId; 2],
    /// Half a period of CLK.
    half: Time,
    /// From the change of the data lines to the edge that takes them.
    setup: Time,
    /// CE# high after a transfer.
    gap: Time,
    /// The latency codes that MR0 and MR4 have.
    latency: usize,
    /// When CLK rose in the last transfer, and when that ended.
    rises: Vec<Time>,
    ended: Time,
}

impl Rig {
    /// The chip before its power-up is over.
    fn cold(timing: Timing) -> Rig {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VDD", "VSS");
        sim.source_add(rails.vcc, rails.gnd, 1.8);
        let mut net = |name: &str| sim.net_add(name);
        let pins = Pins {
            ce: net("CE"),
            clk: net("CLK"),
            adq: std::array::from_fn(|n| net(&format!("DQ{n}"))),
            dqs: [net("DQS0"), net("DQS1")],
        };
        let u1 = sim.component_add("U1", Some("APS512XXN"));
        sim.rails_set(u1, rails);
        let mut chip = sim.build(u1);
        chip.power_from(rails.vcc, rails.gnd);
        let psram = add(&mut chip, pins, timing);
        let on = sim.supply_add("bench VCC", "bench GND", 1.8);
        let bench = sim.component_add("bench", None);
        let mut builder = sim.build(bench).on(on);
        let mut driver = |net: NetId| builder.driver_add(net, Electrical::PLACEHOLDER);
        let (ce, clk) = (driver(pins.ce), driver(pins.clk));
        let (adq, dqs) = (pins.adq.map(&mut driver), pins.dqs.map(driver));
        sim.drive(ce, Drive::High);
        sim.drive(clk, Drive::Low);
        Rig {
            sim,
            psram,
            pins,
            ce,
            clk,
            adq,
            dqs,
            half: ns(5),
            setup: ns(1),
            gap: ns(60),
            latency: 5,
            rises: Vec::new(),
            ended: Time::ZERO,
        }
    }

    /// The chip that no refresh puts off, after its power-up.
    fn new() -> Rig {
        let mut rig = Rig::cold(Timing { refresh: Refresh::Never, ..STANDARD });
        rig.wait(Time::from_us(150));
        rig.transfer(&global_reset());
        rig.wait(Time::from_us(2));
        rig
    }

    /// The same on 16 lines.
    fn wide() -> Rig {
        let mut rig = Rig::new();
        rig.register_write(8, X16 | MR8);
        rig
    }

    /// This rig, whose run goes on after a finding about timing.
    fn lenient(mut self) -> Rig {
        for kind in [
            FindingKind::SetupTime,
            FindingKind::PulseDuration,
            FindingKind::ClockFrequency,
            FindingKind::Protocol,
        ] {
            self.sim.allow(kind);
        }
        self
    }

    fn wait(&mut self, span: Time) {
        self.sim.run_until(self.sim.now() + span).unwrap();
    }

    fn drive(&mut self, Driven { bytes, masks }: Driven) {
        let level = |bit: Option<bool>| match bit {
            Some(true) => Drive::High,
            Some(false) => Drive::Low,
            None => Drive::HighZ,
        };
        for (n, driver) in self.adq.into_iter().enumerate() {
            self.sim.drive(driver, level(bytes[n / 8].map(|byte| byte >> (n % 8) & 1 != 0)));
        }
        for (driver, mask) in self.dqs.into_iter().zip(masks) {
            self.sim.drive(driver, level(mask));
        }
    }

    /// A transfer with an edge of CLK for each of `edges`, the first a rising
    /// one, and CE# high for a while after it. Fails with the fault that
    /// stops the run.
    fn try_transfer(&mut self, edges: &[Driven]) -> Result<(), ComponentFault> {
        self.rises.clear();
        self.sim.drive(self.ce, Drive::Low);
        for (n, &driven) in edges.iter().enumerate() {
            self.step(self.half - self.setup)?;
            self.drive(driven);
            self.step(self.setup)?;
            let is_rising = n % 2 == 0;
            self.sim.drive(self.clk, if is_rising { Drive::High } else { Drive::Low });
            if is_rising {
                self.rises.push(self.sim.now());
            }
        }
        self.step(self.half)?;
        self.sim.drive(self.clk, Drive::Low);
        self.drive(Driven::default());
        self.sim.drive(self.ce, Drive::High);
        self.ended = self.sim.now();
        self.step(self.gap)
    }

    fn step(&mut self, span: Time) -> Result<(), ComponentFault> {
        match self.sim.run_until(self.sim.now() + span) {
            Ok(_) => Ok(()),
            Err(Fault::Component { fault, .. }) => Err(fault),
            Err(fault) => panic!("{fault}"),
        }
    }

    fn transfer(&mut self, edges: &[Driven]) {
        self.try_transfer(edges).unwrap();
    }

    fn level_at(&self, net: NetId, time: Time) -> Level {
        let history = self.sim.nets().history(net);
        history[history.partition_point(|&(at, _)| at <= time) - 1].1
    }

    /// The byte on the lower or the upper eight lines at `time`, if each is at
    /// a clear level.
    fn byte_at(&self, lane: usize, time: Time) -> Option<u8> {
        let lines = &self.pins.adq[8 * lane..][..8];
        lines
            .iter()
            .rev()
            .try_fold(0, |byte, &net| Some(byte << 1 | u8::from(self.level_at(net, time).bit()?)))
    }

    /// The edges of DQS/DM0 or DQS/DM1 in the last transfer, from its first
    /// rise on.
    fn strobes(&self, lane: usize) -> Vec<Time> {
        let history = self.sim.nets().history(self.pins.dqs[lane]).iter();
        history
            .filter(|&&(at, _)| at > self.rises[3] && at <= self.ended)
            .skip_while(|&&(_, level)| level != Level::High)
            .map(|&(at, _)| at)
            .collect()
    }

    /// Read `count` words with `code`, or of the lower eight lines bytes.
    fn read(&mut self, code: u8, address: u32, count: usize) -> Vec<Word> {
        // The last one needs more than a clock to come.
        let mut edges = command(code, address);
        edges.resize(2 * (2 + self.latency) + count + 4, Driven::default());
        self.transfer(&edges);
        let strobes = self.strobes(0).into_iter().take(count);
        strobes.map(|at| [0, 1].map(|lane| self.byte_at(lane, at + ns(1)))).collect()
    }

    /// Read `count` bytes on eight lines.
    fn bytes(&mut self, code: u8, address: u32, count: usize) -> Vec<Option<u8>> {
        self.read(code, address, count).into_iter().map(|[byte, _]| byte).collect()
    }

    /// The edges of a write of `data`, each with the levels of DQS/DM.
    fn write_edges(&self, code: u8, address: u32, data: &[Driven]) -> Vec<Driven> {
        let mut edges = command(code, address);
        let wait = Driven { bytes: [None; 2], masks: [Some(false); 2] };
        edges.resize(2 * (2 + self.latency), wait);
        edges.extend(data);
        edges
    }

    /// Write `bytes` on eight lines.
    fn bytes_write(&mut self, code: u8, address: u32, bytes: &[u8]) {
        let data: Vec<_> = bytes
            .iter()
            .map(|&byte| Driven { bytes: [Some(byte), None], masks: [Some(false), None] })
            .collect();
        let mut edges = self.write_edges(code, address, &data);
        edges.iter_mut().for_each(|edge| edge.masks[1] = None);
        self.transfer(&edges);
    }

    /// Write words on 16 lines, each the lower byte first.
    fn words_write(&mut self, code: u8, address: u32, words: &[[u8; 2]]) {
        let data: Vec<_> = words.iter().map(|&word| word_edge(word, [false; 2])).collect();
        self.transfer(&self.write_edges(code, address, &data));
    }

    fn register_write(&mut self, address: u32, value: u8) {
        self.transfer(&register_write_edges(address, value));
    }

    /// Have reads and writes at `latency`: tables 5 and 17.
    fn latency_set(&mut self, latency: usize) {
        let write = [0b000, 0b100, 0b010, 0b110, 0b001][latency - 3];
        self.register_write(4, write << 5);
        self.register_write(0, (latency as u8 - 3) << 2);
        self.latency = latency;
    }

    fn memory(&mut self, address: usize, count: usize) -> Vec<Option<u8>> {
        self.psram.memory(&mut self.sim, address, count)
    }

    /// The findings so far: of which kind, and about what.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.by)).collect()
    }
}

fn word_edge(word: [u8; 2], masks: [bool; 2]) -> Driven {
    Driven { bytes: word.map(Some), masks: masks.map(Some) }
}

/// The edges with an instruction and an address, which are on the lower eight
/// lines: section 7.4.
fn command(code: u8, address: u32) -> Vec<Driven> {
    let bytes = [[code, code].as_slice(), &address.to_be_bytes()].concat();
    bytes.into_iter().map(|byte| Driven { bytes: [Some(byte), None], masks: [None; 2] }).collect()
}

fn register_write_edges(address: u32, value: u8) -> Vec<Driven> {
    let mut edges = command(REGISTER_WRITE, address);
    edges.extend([Driven { bytes: [Some(value), None], masks: [None; 2] }; 2]);
    edges
}

/// Global Reset, with four clocks.
fn global_reset() -> Vec<Driven> {
    vec![Driven { bytes: [Some(GLOBAL_RESET), None], masks: [None; 2] }; 8]
}

/// Words that count up from `first`, with the complement in the upper byte.
fn counted(first: u8, count: usize) -> Vec<[u8; 2]> {
    (0..count).map(|n| first.wrapping_add(n as u8)).map(|byte| [byte, !byte]).collect()
}

fn known(words: &[[u8; 2]]) -> Vec<Word> {
    words.iter().map(|word| word.map(Some)).collect()
}

fn flat(words: &[[u8; 2]]) -> Vec<Option<u8>> {
    words.iter().flatten().copied().map(Some).collect()
}

/// Tables 4 to 20: a latency code of 5, a drive of 25 Ω, Halfsleep and the
/// vendor "APM", a good die of generation 4 with 512 Mbit, RBX, the refresh at
/// four times the rate and a hybrid wrap of 32 bytes. A register comes with the
/// next one of table 3.
#[test]
fn the_registers_have_the_defaults_of_the_tables() {
    let mut rig = Rig::new();
    let registers =
        [(0, 0b1000), (1, 0b1000_1101), (2, 0b1101_1110), (3, 0b1010_0000), (4, 0x40), (8, 5)];
    for (n, &(address, value)) in registers.iter().enumerate() {
        let (_, next) = registers[(n + 1) % registers.len()];
        let expected = [value, next, value, next].map(Some);
        assert_eq!(rig.bytes(REGISTER_READ, address, 4), expected, "MR{address}");
    }
    assert_eq!(rig.findings(), []);
}

/// Table 16: MR4\[4:3\] enables the slower refreshes, which MR3\[5:4\] shows
/// when it is cool enough (table 14).
#[test]
fn the_self_refresh_flag_follows_what_mr4_allows() {
    let mut rig = Rig::new();
    for (frequency, flag) in [(0b00, 0b10), (0b01, 0b00), (0b10, 0b10), (0b11, 0b01)] {
        rig.register_write(4, 0x40 | frequency << 3);
        let expected = Some(1 << 7 | flag << 4);
        assert_eq!(rig.bytes(REGISTER_READ, 3, 1), [expected], "{frequency:#b}");
    }
}

/// Section 7.5: "Device powers up in X8 mode". Its 64 Mbytes are in reach, and
/// the upper lines stay at high impedance.
#[test]
fn a_read_on_eight_lines_returns_what_a_write_left() {
    let mut rig = Rig::new();
    for address in [0x7FE, SIZE as u32 - 4] {
        rig.bytes_write(WRITE_LINEAR, address, &[0x12, 0x34]);
        assert_eq!(rig.memory(address as usize, 2), [Some(0x12), Some(0x34)]);
        assert_eq!(rig.read(READ, address, 2), [[Some(0x12), None], [Some(0x34), None]]);
    }
    for net in [rig.pins.adq[8], rig.pins.dqs[1]] {
        let history = rig.sim.nets().history(net);
        assert!(history.iter().all(|&(_, level)| level == Level::Floating), "{history:?}");
    }
    assert_eq!(rig.findings(), []);
}

/// Section 7.1: the memory is "word-addressable(X16)". The address is on the
/// lower eight lines (section 7.5), and "CA\[10\] ... is ignored in X16 mode"
/// (section 7.4).
#[test]
fn an_edge_has_a_word_on_16_lines() {
    let mut rig = Rig::wide();
    let words = counted(0x35, 4);
    // Row 0x4D2, column 0x154.
    rig.words_write(WRITE, 0x4D2 << 11 | 0x154, &words);
    assert_eq!(rig.memory(0x4D2 * 2048 + 2 * 0x154, 8), flat(&words));
    for ignored in [0, 1 << 10] {
        assert_eq!(rig.read(READ, 0x4D2 << 11 | ignored | 0x154, 4), known(&words));
    }
    // Back on eight lines, the lower byte of a word is the first.
    rig.register_write(8, MR8);
    let bytes: Vec<_> = flat(&words)[..4].to_vec();
    assert_eq!(rig.bytes(READ, 0x4D2 << 11 | 0x2A8, 4), bytes);
    assert_eq!(rig.findings(), []);
}

/// Figures 3 and 8: both strobes are low from the fourth rising edge on, and
/// rise with the first word. The upper lines "will remain Hi-Z until read
/// latency" (section 7.5). Table 30: tCQLZ is 6 ns, tDQSCK 6.5 ns, tDQSQ 0.4 ns
/// and tHZ 6 ns at most.
#[test]
fn the_upper_lines_follow_the_clock_as_the_lower_ones() {
    let mut rig = Rig::wide();
    rig.words_write(WRITE, 0, &[[0xFF; 2], [0x00; 2]]);
    let from = rig.sim.now();
    rig.read(READ, 0, 2);
    let first = rig.rises[7] + Time::from_ps(6_500);
    for lane in [0, 1] {
        let since = |net, after: Time| -> Vec<_> {
            let history = rig.sim.nets().history(net).iter().copied();
            history.filter(|&(at, _)| at > from && at > after).collect()
        };
        let strobe = since(rig.pins.dqs[lane], from);
        assert_eq!(
            strobe[..3],
            [(rig.rises[3] + ns(6), Level::Low), (first, Level::High), (first + ns(5), Level::Low)]
        );
        assert_eq!(strobe.last(), Some(&(rig.ended + ns(6), Level::Floating)));
        let data = since(rig.pins.adq[8 * lane], rig.rises[3]);
        let skew = Time::from_ps(400);
        assert_eq!(
            data[..4],
            [
                (first, Level::Unknown),
                (first + skew, Level::High),
                (first + ns(5), Level::Unknown),
                (first + ns(5) + skew, Level::Low),
            ]
        );
        assert_eq!(data.last(), Some(&(rig.ended + ns(6), Level::Floating)));
    }
}

/// Table 2 and figure 11: DQS/DM0 masks the lower byte of a word, and DQS/DM1
/// the upper one.
#[test]
fn each_mask_keeps_its_byte_of_a_word() {
    let mut rig = Rig::wide();
    rig.words_write(WRITE, 0x40, &counted(1, 4));
    let masks = [[true, false], [false, true], [true, true], [false, false]];
    let data: Vec<_> = masks.iter().map(|&masks| word_edge([0x55, 0xAA], masks)).collect();
    rig.transfer(&rig.write_edges(WRITE, 0x40, &data));
    let expected = [1, 0xAA, 0x55, !2, 3, !3, 0x55, 0xAA].map(Some);
    assert_eq!(rig.memory(0x80, 8), expected);
}

/// Nobody knows whether a byte is written while its mask floats.
#[test]
fn a_byte_whose_mask_is_not_clear_is_not_known() {
    let mut rig = Rig::wide();
    rig.sim.allow(FindingKind::FloatingInput);
    let mut data = [word_edge([1, 2], [false; 2]), word_edge([3, 4], [false; 2])];
    data[1].masks[1] = None;
    rig.transfer(&rig.write_edges(WRITE, 0, &data));
    assert_eq!(rig.memory(0, 4), [Some(1), Some(2), Some(3), None]);
}

/// Table 20: a burst wraps in 16, 32 or 64 words, and a hybrid one goes on
/// after them, in reads and writes. A row has 1024 words.
#[test]
fn a_burst_on_16_lines_wraps_in_words() {
    let mut rig = Rig::wide();
    for block in 0..4 {
        rig.words_write(WRITE_LINEAR, 256 * block, &counted(block as u8, 256));
    }
    let word = |address: usize| [(address + address / 256) as u8, !(address + address / 256) as u8];
    for (code, block) in [(0b00, 16), (0b01, 32), (0b10, 64)] {
        for is_hybrid in [false, true] {
            rig.register_write(8, X16 | u8::from(is_hybrid) << 2 | code);
            let count = 2 * block + 6;
            let expected: Vec<_> = (0..count)
                .map(|n| if n < block || !is_hybrid { (4 + n) % block } else { n })
                .map(|n| word(0x180 + n))
                .collect();
            assert_eq!(rig.read(READ, 0x184, count), known(&expected), "{block} {is_hybrid}");
        }
    }
    let expected: Vec<_> = [1022, 1023, 0, 1].map(word).to_vec();
    assert_eq!(rig.read(READ_LINEAR, 1022, 4), known(&expected));
    rig.words_write(WRITE, 12, &counted(0x70, 6));
    assert_eq!(rig.memory(24, 8), flat(&counted(0x70, 4)));
    // The block of 64 words of the last MR8.
    assert_eq!(rig.memory(32, 4), flat(&counted(0x74, 2)));
    assert_eq!(rig.findings(), []);
}

/// On eight lines a row has 2048 bytes: table 20.
#[test]
fn a_burst_on_eight_lines_wraps_at_2048_bytes() {
    let mut rig = Rig::new();
    rig.bytes_write(WRITE_LINEAR, 0x17FE, &[1, 2, 3, 4]);
    assert_eq!(rig.memory(0x17FE, 3), [Some(1), Some(2), None]);
    assert_eq!(rig.memory(0x1000, 2), [Some(3), Some(4)]);
}

/// Table 21 and figure 4, "Starting address ‘7FE in X8 mode and ‘3FE in X16
/// mode": with MR8\[3\] a linear read goes on in the next row, after tRBXwait,
/// 65 ns at most (table 30).
#[test]
fn a_linear_read_crosses_rows_once_mr8_allows_it() {
    for (mr8, before, after) in [(MR8, 0x7FE, 0x800), (X16 | MR8, 0x3FE, 0x800)] {
        let mut rig = Rig::new();
        rig.register_write(8, mr8 | RBX);
        rig.words_write(WRITE_LINEAR, before, &counted(1, 2));
        rig.words_write(WRITE_LINEAR, after, &counted(3, 2));
        let mut edges = command(READ_LINEAR, before);
        edges.resize(2 * 20, Driven::default());
        rig.transfer(&edges);
        let strobes = rig.strobes(0);
        let bytes: Vec<_> = strobes.iter().map(|&at| rig.byte_at(0, at + ns(1))).take(4).collect();
        assert_eq!(bytes, [1, 2, 3, 4].map(Some));
        // A clock of 10 ns: the first one after 65 ns.
        assert_eq!(strobes[2] - strobes[0], ns(70));
    }
}

/// Page 1: "RA\[14\] boundary cross is NOT supported between 2 dies", so nobody
/// knows what comes after the first die.
#[test]
fn a_linear_read_does_not_go_on_in_the_other_die() {
    let mut rig = Rig::wide();
    rig.register_write(8, X16 | MR8 | RBX);
    let die = SIZE as u32 / 2;
    rig.words_write(WRITE_LINEAR, die - 2048 + 0x3FE, &counted(1, 2));
    rig.words_write(WRITE_LINEAR, die, &counted(3, 2));
    assert_eq!(rig.read(READ_LINEAR, die, 2), known(&counted(3, 2)));
    let mut edges = command(READ_LINEAR, die - 2048 + 0x3FE);
    edges.resize(2 * 20, Driven::default());
    rig.transfer(&edges);
    let strobes = rig.strobes(0);
    assert_eq!([0, 1].map(|n| rig.byte_at(0, strobes[n] + ns(1))), [Some(1), Some(2)]);
    for lane in [0, 1] {
        assert_eq!(rig.byte_at(lane, strobes[2] + ns(1)), None);
    }
}

/// Tables 5 and 17: the latencies of 3 to 7 are for up to 66, 109, 133, 166 and
/// 200 MHz, in reads and writes.
#[test]
fn each_latency_has_a_highest_clock() {
    let what = (FindingKind::ClockFrequency, "the clock for the latency code");
    for (latency, half) in [(3, 7_576), (4, 4_587), (5, 3_750), (6, 3_000), (7, 2_500)] {
        for (half, is_found) in [(half, false), (half - 1, true)] {
            for writes in [false, true] {
                let mut rig = Rig::wide().lenient();
                rig.half = ns(8);
                rig.words_write(WRITE, 0, &[[0xA5, 0x5A], [0x3C, 0xC3]]);
                rig.latency_set(latency);
                rig.half = Time::from_ps(half);
                if writes {
                    rig.words_write(WRITE, 0, &[[1, 2], [3, 4]]);
                    assert_eq!(rig.memory(0, 4), [1, 2, 3, 4].map(Some));
                } else {
                    assert_eq!(rig.read(READ, 0, 2), known(&[[0xA5, 0x5A], [0x3C, 0xC3]]));
                    let first = rig.rises[2 + latency] + Time::from_ps(6_500);
                    assert_eq!(rig.strobes(0)[0], first);
                }
                // At 200 MHz the clock is too short too.
                let findings = rig.findings();
                assert_eq!(findings.contains(&what), is_found, "{latency} {half} {writes}");
                assert_eq!(findings.is_empty(), !is_found, "{findings:?}");
            }
        }
    }
}

/// Section 6.1: Global Reset "resets all register contents", with the 16 lines.
/// Nothing says that it is for the power-up alone.
#[test]
fn a_global_reset_returns_to_eight_lines() {
    let mut rig = Rig::wide();
    rig.words_write(WRITE, 0, &counted(1, 2));
    rig.transfer(&global_reset());
    rig.wait(Time::from_us(2));
    assert_eq!(rig.memory(0, 2), [None, None]);
    assert_eq!(rig.bytes(REGISTER_READ, 8, 1), [Some(MR8)]);
    assert_eq!(rig.findings(), []);
}

/// Section 6: a command needs the initialisation, and table 29 has 150 µs for
/// tPU before it and 2 µs for tRST after it.
#[test]
fn the_chip_has_to_be_initialised() {
    let mut rig = Rig::cold(STANDARD);
    rig.wait(Time::from_us(150));
    let what = "a command to a PSRAM before the reset that ends its power-up";
    assert_eq!(rig.try_transfer(&command(READ, 0)), Err(ComponentFault::Undefined { what }));

    let mut rig = Rig::cold(STANDARD).lenient();
    rig.wait(Time::from_us(149));
    rig.transfer(&global_reset());
    rig.wait(Time::from_ns(1_900));
    rig.bytes_write(WRITE, 0, &[1, 2]);
    assert_eq!(
        rig.findings(),
        [
            (FindingKind::SetupTime, "Global Reset after power-up (tPU)"),
            (FindingKind::SetupTime, "a command after a reset (tRST)"),
        ]
    );
}

/// Sections 7.1 and 7.2: accesses "must start on even addresses", and a write
/// has two words. Table 3 has MR6 for writes alone.
#[test]
fn a_command_that_is_not_allowed_stops_the_run() {
    let read = |code, address| {
        let mut edges = command(code, address);
        edges.resize(24, Driven::default());
        edges
    };
    let reserved = "a reserved value of a mode register of a PSRAM";
    let rig = Rig::wide();
    let one = rig.write_edges(WRITE, 0, &[word_edge([1, 2], [false; 2])]);
    for (edges, what) in [
        (read(READ, 1), "an odd address of a PSRAM"),
        (read(READ, SIZE as u32), "an address of a PSRAM with bits set that it does not use"),
        (one, "a write of a PSRAM of no data, or of half a clock"),
        (read(REGISTER_READ, 6), "a read of the write-only mode register MR6 of a PSRAM"),
        (register_write_edges(0, 0b101 << 2), reserved),
        (register_write_edges(4, 0b101 << 5), reserved),
        (register_write_edges(8, 1 << 7), reserved),
        (register_write_edges(8, 1 << 4), reserved),
    ] {
        let fault = Rig::wide().try_transfer(&edges);
        assert_eq!(fault, Err(ComponentFault::Undefined { what }));
    }
}

/// Section 7.8 and table 18: F0h enters Halfsleep, and C0h Deep Power Down.
/// Table 17 has the partial refresh.
#[test]
fn the_low_power_modes_have_no_model() {
    for (address, value, what) in [
        (6, 0xF0, "the Halfsleep and Deep Power Down modes of a PSRAM (MR6)"),
        (6, 0xC0, "the Halfsleep and Deep Power Down modes of a PSRAM (MR6)"),
        (4, 0x41, "the partial array self refresh of a PSRAM (MR4 PASR)"),
    ] {
        let fault = Rig::new().try_transfer(&register_write_edges(address, value));
        assert_eq!(fault, Err(ComponentFault::Unmodelled { what }));
    }
}

/// Tables 29 and 30: tSP and tDS are 0.5 ns, on the upper lines too.
#[test]
fn the_data_have_to_be_steady_before_the_clock() {
    let what = (FindingKind::SetupTime, "A/DQ and DM before CLK (tSP, tDS)");
    for (setup, is_found) in [(500, false), (499, true)] {
        let mut rig = Rig::wide().lenient();
        // Only the upper lines change at the last edge.
        let data = [word_edge([0, 0], [false; 2]), word_edge([0, 0xFF], [false; 2])];
        let edges = rig.write_edges(WRITE, 0, &data);
        let (last, before) = edges.split_last().unwrap();
        rig.sim.drive(rig.ce, Drive::Low);
        for (n, &driven) in before.iter().enumerate() {
            rig.wait(ns(3));
            rig.drive(driven);
            rig.wait(ns(2));
            rig.sim.drive(rig.clk, if n % 2 == 0 { Drive::High } else { Drive::Low });
        }
        rig.wait(ns(5) - Time::from_ps(setup));
        rig.drive(*last);
        rig.wait(Time::from_ps(setup));
        rig.sim.drive(rig.clk, Drive::Low);
        rig.wait(ns(5));
        assert_eq!(!rig.findings().is_empty(), is_found, "{setup}");
        assert!(rig.findings().iter().all(|&found| found == what), "{:?}", rig.findings());
    }
}

/// Table 29: tCPH is 24 ns at 200 MHz.
#[test]
fn ce_has_to_be_high_between_commands() {
    for (high, expected) in
        [(24_000, None), (23_999, Some((FindingKind::PulseDuration, "CE# high (tCPH)")))]
    {
        let mut rig = Rig::new().lenient();
        rig.gap = Time::from_ps(high);
        rig.register_write(0, 0b1000);
        rig.register_write(0, 0b1000);
        assert_eq!(rig.findings().first().copied(), expected, "{high}");
    }
}

/// The four parts of table 1 come to be from their descriptions. Table 29: tCEM
/// is 1 µs for the extended temperature, and 4 µs for the standard one.
#[test]
fn the_extended_parts_may_be_selected_for_less_time() {
    for (description, longest) in [
        (&APS512XXN_OBR_BG, 4),
        (&APS512XXN_OBR_BE, 4),
        (&APS512XXN_OBRX_BG, 1),
        (&APS512XXN_OBRX_BE, 1),
    ] {
        for (extra, is_found) in [(Time::ZERO, false), (Time::from_ps(1), true)] {
            let mut bench = Bench::new(description, None);
            bench.sim.allow(FindingKind::Protocol);
            bench.set(&["CE"], true);
            bench.set(&["CLK"], false);
            bench.run(Time::from_us(150));
            bench.set(&["CE"], false);
            bench.run(Time::from_us(longest) + extra);
            let findings = bench.findings();
            assert_eq!(!findings.is_empty(), is_found, "{findings:?}");
            assert!(findings.iter().all(|&(kind, _)| kind == FindingKind::Protocol));
        }
    }
}
