//! Tests of both OCTOSPIs on a whole STM32U585, each with a W25Q16JV.
//!
//! Port 1 is on PA2 (NCS), PA3 (CLK), PB1, PB0, PA7 and PA6 (IO0 to IO3) and
//! PC1, PC2, PC3 and PC0 (IO4 to IO7), and port 2 on PF6 (NCS), PF4 (CLK) and
//! PF0 to PF3 (IO0 to IO3): DS13086 rev 10 tables 28 and 29. SYSCLK is the
//! kernel clock of both, and runs at 4 MHz, as after a reset.

use microsim_core::{Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::w25q16jv::{self, Part};

use super::*;
use crate::octospi::tests::{READER, SIZED, ccr, finding, image, what};
use crate::octospi::{ABORT, BUSY, CKMODE, EN, FTF, SMF, TCF, reg as spi};
use crate::rcc::u5::tests::pass;
use crate::stm32u585::{Config, Param, Standalone, device};

mod second;

/// RM0456 rev 7 table 6.
const BASES: [u32; 2] = [0x420D_1400, 0x420D_2400];
const OCTOSPIM: u32 = 0x420C_4000;
const GPIOA: u32 = 0x4202_0000;
const GPIOB: u32 = 0x4202_0400;
const GPIOC: u32 = 0x4202_0800;
const GPIOF: u32 = 0x4202_1400;
/// RCC_AHB2RSTR1, RCC_AHB2ENR1 and RCC_AHB2ENR2 (sections 11.8.25, 11.8.31 and
/// 11.8.32).
const AHB2RSTR1: u32 = 0x4602_0C64;
const AHB2ENR1: u32 = 0x4602_0C8C;
const AHB2ENR2: u32 = 0x4602_0C90;
const OCTOSPIMEN: u32 = 1 << 21;
const OCTOSPIS: u32 = 1 << 4 | 1 << 8;

/// The windows of both: table 6.
const WINDOWS: [u32; 2] = [0x9000_0000, 0x7000_0000];

/// The mailbox of [`READER`].
const MAILBOX: u32 = 0x2000_0800;

const INDIRECT_READ: u32 = 1 << 28;
const POLLING: u32 = 2 << 28;
const MAPPED: u32 = 3 << 28;
const DATA_READ: u32 = 0x03;

const PORT_1: [&str; 6] = ["PA2", "PA3", "PB1", "PB0", "PA7", "PA6"];
const PORT_2: [&str; 6] = ["PF6", "PF4", "PF0", "PF1", "PF2", "PF3"];
/// The same with IO4 to IO7 for the memory's IO0 to IO3.
const PORT_1_HIGH: [&str; 6] = ["PA2", "PA3", "PC1", "PC2", "PC3", "PC0"];

/// A period of the kernel clock, of which CLK has two.
const CYCLE: Time = Time::from_ns(250);

struct Bench {
    mcu: Standalone,
    /// The nets of each memory: NCS, CLK, and IO0 to IO3.
    nets: [[NetId; 6]; 2],
}

/// What the memory of each has: the second one the inverse of the first.
fn images() -> [Vec<u8>; 2] {
    [image(), image().iter().map(|byte| !byte).collect()]
}

fn word_of(memory: usize, address: u32) -> u32 {
    let address = address as usize;
    u32::from_le_bytes(images()[memory][address..address + 4].try_into().unwrap())
}

/// The chip with a memory on each of `places`, the pins of both ports, and both
/// OCTOSPIs and the OCTOSPIM clocked.
fn board(revision: &str, places: [[&str; 6]; 2]) -> Bench {
    let config = Config::new(device()).revision(revision).unwrap();
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(READER, EM_ARM).unwrap()).unwrap();
    let nets = places.map(|pins| pins.map(|pin| mcu.pad(pin).unwrap()));
    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    for (name, (nets, image)) in ["U2", "U3"].into_iter().zip(nets.iter().zip(images())) {
        let memory = sim.component_add(name, Some("W25Q16JV"));
        sim.rails_set(memory, rails);
        let &[cs, clk, di, r#do, wp, hold] = nets;
        let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
        let timing = w25q16jv::Timing::MAX_3V0;
        w25q16jv::add(&mut sim.build(memory), pins, Part::Iq, timing, &image);
        let pull = sim.build(bench).driver_add(cs, INTERNAL);
        sim.drive(pull, Drive::PullUp);
    }
    let mut b = Bench { mcu, nets };
    // Past tVSL and tPUW of the memories.
    b.pass(Time::from_ms(6));
    b.or(AHB2ENR1, 0b10_0111 | OCTOSPIMEN).or(AHB2ENR2, OCTOSPIS);
    for (port, low, pins) in [
        (GPIOA, 0xAA00_AA00, 0xF0F0),
        (GPIOB, 0xAA, 0xF),
        (GPIOC, 0xAAA3, 0xFF),
        (GPIOF, 0x0505_5555, 0x33FF),
    ] {
        let moder = b.peek(port);
        b.poke(port + 0x20, low).poke(port, moder & !pins | 0xAAAA & pins);
    }
    b
}

/// Each memory on a port of its own.
fn bench() -> Bench {
    board("U", [PORT_1, PORT_2])
}

/// NCS of each memory on a port of its own, and the rest of port 1 shared, with
/// `cr` in OCTOSPIM_CR besides MUXEN. Both may use the bus for 64 cycles of CLK
/// at a time.
fn shared(cr: u32) -> Bench {
    let mut b = board("U", [PORT_1, [PORT_2[0], "PA3", "PB1", "PB0", "PA7", "PA6"]]);
    b.route(MUXEN | cr, PORTS_RESET[0], NCSEN | NCSSRC);
    for index in 0..2 {
        b.set(index, spi::DCR3, 63);
    }
    b.enable();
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

    /// What the model refuses in writing `value` to `addr`.
    fn refused(&mut self, addr: u32, value: u32) -> String {
        what(self.mcu.write(addr, Size::Word, value).unwrap_err())
    }

    fn pass(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    /// Let `time` pass, and return the fault that stops the run.
    fn stops(&mut self, time: Time) -> Fault {
        let until = self.now() + time;
        self.mcu.advance_to(until).unwrap_err()
    }

    fn now(&self) -> Time {
        self.mcu.sim.now()
    }

    fn route(&mut self, cr: u32, p1cr: u32, p2cr: u32) -> &mut Self {
        self.poke(OCTOSPIM + reg::CR, cr);
        self.poke(OCTOSPIM + reg::P1CR, p1cr).poke(OCTOSPIM + reg::P2CR, p2cr)
    }

    /// Write a register of the OCTOSPI `index`, from 0.
    fn set(&mut self, index: usize, offset: u32, value: u32) -> &mut Self {
        self.poke(BASES[index] + offset, value)
    }

    fn get(&mut self, index: usize, offset: u32) -> u32 {
        self.peek(BASES[index] + offset)
    }

    /// Enable both for a memory of 2 Mbytes, with CLK at 2 MHz.
    fn enable(&mut self) -> &mut Self {
        for index in 0..2 {
            self.set(index, spi::DCR1, SIZED).set(index, spi::DCR2, 1).set(index, spi::CR, EN);
        }
        self
    }

    /// Begin to read `count` bytes from `address`.
    fn read_start(&mut self, index: usize, address: u32, count: u32) -> &mut Self {
        self.set(index, spi::CR, EN | INDIRECT_READ).set(index, spi::CCR, ccr(1, 1, 1));
        self.set(index, spi::DLR, count - 1).set(index, spi::IR, DATA_READ);
        self.set(index, spi::AR, address)
    }

    /// Take `count` bytes, as they come.
    #[track_caller]
    fn take(&mut self, index: usize, count: usize) -> Vec<u8> {
        let take = |_| {
            self.until(index, FTF | TCF);
            self.mcu.read(BASES[index] + spi::DR, Size::Byte).unwrap() as u8
        };
        (0..count).map(take).collect()
    }

    #[track_caller]
    fn until(&mut self, index: usize, flags: u32) -> &mut Self {
        for _ in 0..40_000 {
            if self.get(index, spi::SR) & flags != 0 {
                return self;
            }
            self.pass(CYCLE);
        }
        panic!("OCTOSPI{}_SR is {:#x}", index + 1, self.get(index, spi::SR));
    }

    /// Check that the OCTOSPI `index` reads the memory `memory`.
    #[track_caller]
    fn assert_reads(&mut self, index: usize, memory: usize) {
        self.read_start(index, 0x1234, 8);
        assert_eq!(self.take(index, 8), images()[memory][0x1234..0x123C]);
        self.until(index, TCF).set(index, spi::FCR, TCF);
    }

    /// Have both map their memories, for Read Data (03h).
    fn map(&mut self) -> &mut Self {
        for index in 0..2 {
            self.set(index, spi::CCR, ccr(1, 1, 1)).set(index, spi::IR, DATA_READ);
            self.set(index, spi::CR, EN | MAPPED);
        }
        self
    }

    /// Have the core read at `addresses`, in accesses of `size`.
    fn loads_start(&mut self, size: Size, addresses: &[u32]) -> &mut Self {
        for (index, &address) in (0..).zip(addresses) {
            self.poke(MAILBOX + 0x10 + 4 * index, address);
        }
        self.poke(MAILBOX + 4, size.bytes().ilog2()).poke(MAILBOX, addresses.len() as u32)
    }

    #[track_caller]
    fn loads(&mut self, addresses: &[u32]) -> Vec<u32> {
        self.loads_start(Size::Word, addresses);
        for _ in 0..4_000 {
            if self.peek(MAILBOX) == 0 {
                let result = |index| self.peek(MAILBOX + 0x100 + 4 * index);
                return (0..addresses.len() as u32).map(result).collect();
            }
            self.pass(Time::from_us(1));
        }
        panic!("the core still waits");
    }

    /// When NCS of each memory was low after `from`, in order.
    fn commands(&self, from: Time) -> Vec<(usize, Time, Time)> {
        let mut commands = Vec::new();
        for (memory, nets) in self.nets.iter().enumerate() {
            let mut fell = None;
            for &(at, level) in self.mcu.nets().history(nets[0]).iter() {
                match level {
                    Level::Low if at > from => fell = Some(at),
                    Level::High => commands.extend(fell.take().map(|fell| (memory, fell, at))),
                    _ => {}
                }
            }
            commands.extend(fell.map(|fell| (memory, fell, self.now())));
        }
        commands.sort_by_key(|command| command.1);
        commands
    }

    #[track_caller]
    fn clean(&self) {
        assert!(self.mcu.sim.findings().is_empty(), "{:?}", self.mcu.sim.findings());
    }
}

/// How many cycles of the kernel clock `time` is.
fn cycles(time: Time) -> u64 {
    assert_eq!(time.as_ps() % CYCLE.as_ps(), 0);
    time.as_ps() / CYCLE.as_ps()
}

/// RM0456 rev 7 section 29.5: the reset values and the bits of the registers.
/// No document has them take less than a word.
#[test]
fn the_registers_hold_what_is_written_and_refuse_reserved_bits() {
    let mut b = bench();
    for (offset, reset, bits) in
        [(0, 0, 0x00FF_0001), (4, 0x0301_0111, 0x0707_0333), (8, 0x0705_0333, 0x0707_0333)]
    {
        let addr = OCTOSPIM + offset;
        assert_eq!(b.peek(addr), reset, "{offset}");
        b.poke(addr, bits);
        assert_eq!(b.peek(addr), bits, "{offset}");
        for bit in (0..32).map(|bit| 1 << bit).filter(|bit| bits & bit == 0) {
            assert_eq!(b.refused(addr, bit), "a reserved bit of an OCTOSPIM register");
        }
        assert_eq!(b.peek(addr), bits, "{offset}");
        let fault = b.mcu.write(addr, Size::Byte, 0).unwrap_err();
        assert!(what(fault).contains("not of a word"));
        b.poke(addr, 0);
    }
}

/// Section 29.4.3: "In the default out-of-reset configuration, the OCTOSPI1 and
/// OCTOSPI2 signals are mapped, respectively, on Port 1 and on Port 2." Both
/// work at the same time. Table 6 has the memory of OCTOSPI2 at 0x7000 0000.
#[test]
fn each_octospi_has_a_port_of_its_own_after_a_reset() {
    let mut b = bench();
    b.enable();
    b.read_start(0, 0x100, 16).read_start(1, 0x200, 16);
    b.pass(Time::from_us(30));
    assert!((0..2).all(|index| b.get(index, spi::SR) & BUSY != 0));
    for (index, at) in [(0, 0x100), (1, 0x200)] {
        assert_eq!(b.take(index, 16), images()[index][at..at + 16]);
        b.until(index, TCF).set(index, spi::FCR, TCF);
    }
    b.map();
    let addresses = [WINDOWS[0] + 0x40, WINDOWS[1] + 0x40, WINDOWS[1] + 0x1F_FFFC];
    assert_eq!(b.loads(&addresses), [word_of(0, 0x40), word_of(1, 0x40), word_of(1, 0x1F_FFFC)]);
    b.clean();
}

/// Section 29.4.3: NCS, CLK and the lines of a port "can be mapped
/// independently" to either OCTOSPI, so that they may change places.
#[test]
fn the_ports_change_places() {
    let mut b = bench();
    b.route(0, PORTS_RESET[1], PORTS_RESET[0]).enable();
    b.assert_reads(0, 1);
    b.assert_reads(1, 0);
    // And back, with both disabled.
    b.set(0, spi::CR, 0).set(1, spi::CR, 0);
    b.route(0, PORTS_RESET[0], PORTS_RESET[1]).enable();
    b.assert_reads(0, 0);
    b.assert_reads(1, 1);
    b.clean();
}

/// Section 29.5.2: IOHSRC at 00 has "OCTOSPI1_IO\[3:0\]" on IO4 to IO7 of the
/// port, for a memory with four lines there.
#[test]
fn the_low_lines_go_to_the_high_half_of_a_port() {
    let mut b = board("U", [PORT_1_HIGH, PORT_2]);
    b.route(0, CLKEN | NCSEN | IOHEN, PORTS_RESET[1]).enable();
    b.assert_reads(0, 0);
    // So does OCTOSPI2's, at 10.
    b.set(0, spi::CR, 0).set(1, spi::CR, 0);
    let second = CLKEN | CLKSRC | NCSEN | NCSSRC | IOHEN | 0b10 << 25;
    b.route(0, second, 0).enable();
    b.assert_reads(1, 0);
    b.clean();
}

/// Section 29.5.2: a function of a port whose enable bit is clear "is
/// disabled", and nothing drives its pins.
#[test]
fn a_disabled_function_drives_nothing() {
    let ports = PORTS_RESET[0];
    for (bit, pin) in [(NCSEN, 0), (CLKEN, 1), (IOLEN, 2)] {
        let mut b = bench();
        b.route(0, ports & !bit, PORTS_RESET[1]).enable();
        b.pass(Time::from_us(1));
        let expected = if bit == NCSEN { Level::High } else { Level::Floating };
        assert_eq!(b.mcu.nets().level(b.nets[0][pin]), expected, "{bit:#x}");
        // The other port does not mind.
        b.assert_reads(1, 1);
    }
    // Without the upper lines a memory with four works.
    let mut b = bench();
    b.route(0, ports & !IOHEN & !DQSEN, PORTS_RESET[1]).enable();
    b.assert_reads(0, 0);
    b.clean();
}

/// Section 29.4.3: "When several I/O pins have the same configuration and are
/// enabled at the same time, the result can be unpredictable."
#[test]
fn two_functions_with_one_source_are_a_fault_once_an_octospi_is_enabled() {
    let [first, second] = PORTS_RESET;
    for (ports, is_fault) in [
        ([first, first], true),
        ([first, second & !CLKSRC], true),
        ([first, second & !NCSSRC], true),
        ([first, second & !DQSSRC], true),
        // OCTOSPI1's lower half on both of port 1, and on port 2.
        ([first & !IOHSRC, second], true),
        ([first, second & !IOLSRC], true),
        // Only one of the two is enabled.
        ([first & !IOHSRC & !IOLEN, second], false),
        ([first, second & !(CLKSRC | CLKEN)], false),
    ] {
        let mut b = bench();
        b.route(0, ports[0], ports[1]);
        if is_fault {
            let what = b.refused(BASES[1], EN);
            assert!(what.contains("have one source"), "{what}");
        } else {
            b.set(1, spi::CR, EN);
        }
    }
}

/// Section 29.4.3: "The OCTOSPIM configuration can be changed only when all
/// OCTOSPIs are disabled."
#[test]
fn a_change_while_an_octospi_is_enabled_is_a_fault() {
    for index in 0..2 {
        for (offset, value) in [(reg::CR, 1 << 16), (reg::P1CR, 0), (reg::P2CR, 0)] {
            let mut b = bench();
            b.set(index, spi::CR, EN);
            // The same value again is no change.
            let old = b.peek(OCTOSPIM + offset);
            b.poke(OCTOSPIM + offset, old);
            let what = b.refused(OCTOSPIM + offset, value);
            assert!(what.contains("while an OCTOSPI is enabled"), "{what}");
        }
    }
}

/// No document says whether the pins work without the clock of the OCTOSPIM, so
/// an OCTOSPI needs it.
#[test]
fn an_octospi_needs_the_clock_of_the_octospim() {
    let mut b = bench();
    let enr = b.peek(AHB2ENR1);
    b.poke(AHB2ENR1, enr & !OCTOSPIMEN);
    let what = what(b.mcu.read(OCTOSPIM, Size::Word).unwrap_err());
    assert_eq!(what, "the OCTOSPIM with its clock disabled in RCC");
    for base in BASES {
        let what = b.refused(base, EN);
        assert!(what.contains("the clock of the OCTOSPIM disabled"), "{what}");
    }
    let mut b = bench();
    b.set(0, spi::CR, EN).set(1, spi::CR, EN).set(0, spi::CR, 0);
    let what = b.refused(AHB2ENR1, enr & !OCTOSPIMEN);
    assert!(what.contains("stopping the clock of the OCTOSPIM"), "{what}");
    b.set(1, spi::CR, 0).poke(AHB2ENR1, enr & !OCTOSPIMEN);
}

/// Section 11.8.25: OCTOSPIMRST resets the registers.
#[test]
fn a_reset_by_rcc_restores_the_routes() {
    let mut b = bench();
    b.route(MUXEN, 0, 0).poke(AHB2RSTR1, OCTOSPIMEN).poke(AHB2RSTR1, 0);
    let registers = [0, 4, 8].map(|offset| b.peek(OCTOSPIM + offset));
    assert_eq!(registers, [0, PORTS_RESET[0], PORTS_RESET[1]]);
    b.enable().assert_reads(1, 1);
    // A reset that changes nothing does no harm, and another is a change.
    b.poke(AHB2RSTR1, OCTOSPIMEN).poke(AHB2RSTR1, 0).assert_reads(1, 1);
    b.set(0, spi::CR, 0).set(1, spi::CR, 0).poke(OCTOSPIM, 1 << 16).enable();
    b.poke(AHB2RSTR1, OCTOSPIMEN);
    let what = what(b.stops(CYCLE));
    assert!(what.contains("a reset of the OCTOSPIM"), "{what}");
}

/// Section 29.4.4: "the OCTOSPIs are time-multiplexed over the same bus". Both
/// memories are on CLK and the lines of port 1, and only one NCS is low.
#[test]
fn both_octospis_share_a_port_in_multiplexed_mode() {
    let mut b = shared(0);
    b.assert_reads(0, 0);
    b.assert_reads(1, 1);
    let from = b.now();
    b.map();
    let addresses: Vec<u32> =
        (0..16).map(|n| WINDOWS[n as usize % 2] + 0x800 + 0x40 * (n / 2)).collect();
    let expected: Vec<u32> =
        (0..16).map(|n| word_of(n as usize % 2, 0x800 + 0x40 * (n / 2))).collect();
    assert_eq!(b.loads(&addresses), expected);
    let commands = b.commands(from);
    assert!(commands.len() >= 16);
    assert!(commands.windows(2).all(|pair| pair[0].2 < pair[1].1), "{commands:?}");
    b.clean();
}

/// Section 29.5.2: in multiplexed mode the sources of OCTOSPI2 but for NCS are
/// "unused", as all are "seen from OCTOSPI1" (section 29.4.4).
#[test]
fn the_sources_of_octospi2_are_unused_in_multiplexed_mode() {
    let mut b = bench();
    b.route(MUXEN, PORTS_RESET[0], PORTS_RESET[1]);
    b.set(0, spi::DCR3, 63).set(1, spi::DCR3, 63).enable();
    b.assert_reads(0, 0);
    let levels = b.nets[1].map(|net| b.mcu.nets().level(net));
    assert_eq!(levels[0], Level::High);
    assert!(levels[1..].iter().all(|&level| level == Level::Floating), "{levels:?}");
}

/// Section 28.4.7: "If the number of clock cycles reaches the MAXTRAN + 1
/// value, and if the second OCTOSPI requests access, the NCS is released and a
/// new transaction is issued to address the next data. If the second OCTOSPI
/// does not request an access, the transaction is not stopped and the NCS is
/// not released."
#[test]
fn maxtran_ends_a_command_only_for_the_other_octospi() {
    let mut b = shared(0);
    b.set(0, spi::DCR3, 99);
    let from = b.now();
    b.read_start(0, 0x400, 32);
    assert_eq!(b.take(0, 32), images()[0][0x400..0x420]);
    b.until(0, TCF).set(0, spi::FCR, TCF);
    assert_eq!(b.commands(from).len(), 1);

    let from = b.now();
    b.read_start(0, 0x400, 32).read_start(1, 0x500, 2);
    b.until(0, TCF).until(1, TCF);
    assert_eq!(b.take(0, 32), images()[0][0x400..0x420]);
    assert_eq!(b.take(1, 2), images()[1][0x500..0x502]);
    let commands = b.commands(from);
    assert_eq!(commands.iter().map(|command| command.0).collect::<Vec<_>>(), [0, 1, 0]);
    // The command and the address take 32 cycles of CLK of two cycles each, and
    // a byte 8, so 9 bytes end after 104.
    let low = cycles(commands[0].2 - commands[0].1) / 2;
    assert!((104..=106).contains(&low), "{low}");
    b.clean();
}

/// A command that is past MAXTRAN when the other asks ends after its byte.
#[test]
fn a_late_request_ends_a_long_command_at_once() {
    let mut b = shared(0);
    let from = b.now();
    b.read_start(0, 0x400, 32).pass(Time::from_us(60)).read_start(1, 0x500, 2);
    let asked = b.now();
    b.until(1, TCF);
    let commands = b.commands(from);
    assert_eq!(commands[0].0, 0);
    assert!(commands[0].2 > asked && commands[0].2 - asked <= Time::from_us(6), "{commands:?}");
    assert_eq!(b.take(0, 32), images()[0][0x400..0x420]);
    b.clean();
}

/// So does one that is stalled with a full FIFO, in indirect mode and with what
/// it reads ahead in memory-mapped mode.
#[test]
fn a_stalled_command_leaves_the_bus_to_the_other() {
    for is_mapped in [false, true] {
        let mut b = shared(0);
        let from = b.now();
        if is_mapped {
            b.map();
            assert_eq!(b.loads(&[WINDOWS[0] + 0x400]), [word_of(0, 0x400)]);
        } else {
            b.read_start(0, 0x400, 64);
        }
        b.pass(Time::from_us(300));
        assert_eq!(b.commands(from).len(), 1);
        assert_eq!(b.get(0, spi::SR) >> 8 & 0x3F, 32);
        assert_eq!(b.mcu.nets().level(b.nets[0][0]), Level::Low);
        if is_mapped {
            assert_eq!(b.loads(&[WINDOWS[1] + 0x100]), [word_of(1, 0x100)]);
            let addresses: Vec<u32> = (0..20).map(|n| WINDOWS[0] + 0x400 + 4 * n).collect();
            let expected: Vec<u32> = (0..20).map(|n| word_of(0, 0x400 + 4 * n)).collect();
            assert_eq!(b.loads(&addresses), expected);
        } else {
            b.assert_reads(1, 1);
            assert_eq!(b.take(0, 64), images()[0][0x400..0x440]);
        }
        b.clean();
    }
}

/// Section 29.5.1: REQ2ACK_TIME "defines the time between two transactions. The
/// value is the number of OCTOSPI clock cycles - 1".
#[test]
fn req2ack_time_is_between_the_commands_of_both() {
    for value in [0, 9, 255] {
        let mut b = shared(value << 16);
        let from = b.now();
        b.read_start(0, 0, 4).read_start(1, 0, 4);
        b.until(1, TCF).until(0, TCF);
        let commands = b.commands(from);
        assert_eq!(commands.len(), 2);
        assert_eq!(cycles(commands[1].1 - commands[0].2), u64::from(value) + 1);
        b.clean();
    }
}

/// Section 29.4.4: "an arbitration phase occurs, which is round-robin: when
/// another OCTOSPI requests the bus, it gets it."
#[test]
fn two_busy_octospis_take_turns() {
    let mut b = shared(0);
    let from = b.now();
    b.read_start(0, 0, 32).read_start(1, 0, 32);
    b.until(0, TCF).until(1, TCF);
    let turns: Vec<_> = b.commands(from).iter().map(|command| command.0).collect();
    assert!(turns.len() > 6);
    assert!(turns.windows(2).all(|pair| pair[0] != pair[1]), "{turns:?}");
    for index in 0..2 {
        assert_eq!(b.take(index, 32), images()[index][..32]);
    }
    b.clean();
}

/// Section 28.4.7 has the refresh end a command whether the other asks or not,
/// and section 29.4.4 takes it in place of MAXTRAN.
#[test]
fn refresh_shares_the_bus_too() {
    let mut b = shared(0);
    for index in 0..2 {
        b.set(index, spi::CR, 0).set(index, spi::DCR3, 0).set(index, spi::DCR4, 80);
        b.set(index, spi::CR, EN);
    }
    let from = b.now();
    b.read_start(0, 0, 16).read_start(1, 0, 16);
    b.until(0, TCF).until(1, TCF);
    assert!(b.commands(from).len() > 2);
    for index in 0..2 {
        assert_eq!(b.take(index, 16), images()[index][..16]);
    }
    b.clean();
}

/// Section 29.4.4: "the auto polling interval time of the OCTOSPI, when used,
/// may increase".
#[test]
fn polling_works_between_the_commands_of_the_other() {
    let mut b = shared(0);
    // Read Status Register-1 (05h) until BUSY is clear, every 40 cycles.
    b.set(1, spi::CR, EN | POLLING).set(1, spi::PSMKR, 1).set(1, spi::PSMAR, 1);
    b.set(1, spi::PIR, 40).set(1, spi::DLR, 0).set(1, spi::CCR, ccr(1, 0, 1));
    b.set(1, spi::IR, 0x05);
    b.read_start(0, 0x2000, 32);
    assert_eq!(b.take(0, 32), images()[0][0x2000..0x2020]);
    assert_eq!(b.get(1, spi::SR) & SMF, 0);
    assert!(b.get(1, spi::SR) & BUSY != 0);
    b.clean();
}

/// An abort ends the wait for the bus, and the other goes on.
#[test]
fn an_abort_ends_the_wait_for_the_bus() {
    for stop in [EN | ABORT, 0] {
        let mut b = shared(0);
        b.set(0, spi::DCR3, 255);
        let from = b.now();
        b.read_start(0, 0x400, 32).pass(Time::from_us(20)).read_start(1, 0, 4);
        b.pass(Time::from_us(20));
        assert!(b.get(1, spi::SR) & BUSY != 0);
        b.set(1, spi::CR, stop).pass(Time::from_us(2));
        assert_eq!(b.get(1, spi::SR) & BUSY, 0);
        b.until(0, TCF);
        assert_eq!(b.take(0, 32), images()[0][0x400..0x420]);
        let commands = b.commands(from);
        assert_eq!((commands.len(), commands[0].0), (1, 0));
        b.clean();
    }
}

/// An OCTOSPI that is reset or disabled with the bus leaves it.
#[test]
fn a_reset_octospi_leaves_the_bus() {
    for is_reset in [false, true] {
        let mut b = shared(0);
        b.read_start(0, 0x400, 64).pass(Time::from_us(300));
        if is_reset {
            b.poke(AHB2RSTR1 + 4, 1 << 4).poke(AHB2RSTR1 + 4, 0);
        } else {
            b.set(0, spi::CR, 0);
        }
        b.pass(Time::from_us(2));
        let from = b.now();
        b.assert_reads(1, 1);
        assert_eq!(b.commands(from).len(), 1);
        b.clean();
    }
}

/// Section 29.4.4: "only clock mode 0 is supported on the OCTOSPIs", and
/// "either the fairness counter or the refresh timeout counter of both OCTOSPI
/// interfaces must be activated". ES0499 rev 12 section 2.6.3 has the data of a
/// read corrupted in clock mode 3.
#[test]
fn multiplexed_mode_needs_clock_mode_0_and_a_limit() {
    for (offset, value, expected) in
        [(spi::DCR1, SIZED | CKMODE, "clock mode 3"), (spi::DCR3, 0, "neither MAXTRAN nor REFRESH")]
    {
        let mut b = shared(0);
        b.set(1, offset, value).read_start(1, 0, 4);
        let what = what(b.stops(Time::from_us(50)));
        assert!(what.contains(expected), "{what}");
    }
    // Neither matters on a port of its own.
    let mut b = bench();
    b.enable().set(0, spi::DCR1, SIZED | CKMODE);
    b.assert_reads(0, 0);
    b.clean();
}

/// Section 28.4.7: "The MAXTRAN\[7:0\] value must be greater than the minimal
/// transaction size".
#[test]
fn a_maxtran_shorter_than_a_command_is_a_fault() {
    let mut b = shared(0);
    b.set(0, spi::DCR3, 20).read_start(0, 0, 4).read_start(1, 0, 4);
    let what = what(b.stops(Time::from_us(50)));
    assert!(what.contains("too short"), "{what}");
}

/// ES0499 rev 12 section 2.6.7: a narrow read whose word is not read to its
/// end, and a read of the next word "before the completion of the previous read
/// memory prefetch", get wrong data. Section 2.6.5 has the same at a boundary.
/// Table 3 has both on revision X.
#[test]
fn a_read_after_skipped_bytes_is_an_erratum_on_revision_x() {
    for (revision, strikes) in [("X", true), ("W", false), ("U", false)] {
        for window in WINDOWS {
            let mut b = board(revision, [PORT_1, PORT_2]);
            b.enable().map();
            b.loads_start(Size::Half, &[window + 0x100, window + 0x104]);
            if strikes {
                let (kind, by) = finding(b.stops(Time::from_us(200)));
                assert_eq!(kind, FindingKind::Erratum);
                assert!(by.contains("2.6.7"), "{by}");
            } else {
                b.pass(Time::from_us(200)).clean();
            }
        }
    }
}
