//! Tests of OCTOSPI1 on a whole STM32U545 with a W25Q16JV on its pins.
//!
//! OCTOSPI1 is on PA2 (NCS), PA3 (CLK), PB1 (IO0), PB0 (IO1), PA7 (IO2) and PA6
//! (IO3), with AF10 (DS14216 rev 5 table 28). SYSCLK is its kernel clock, and
//! runs at 4 MHz, as after a reset. The core executes [`READER`], and the test
//! reads and writes registers as a debugger would.

use microsim_asm::thumb_asm;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::w25q16jv::{self, Flash, Part, SIZE};

use super::*;
use crate::dlyb::{self, DEN, LNG, LNGF, SEN, UNIT};
use crate::rcc::u5::tests::pass;
use crate::stm32u545::{Config, Param, Standalone, device};

mod clocks;
mod delay_block;
mod hspi;
mod hspi_psram;
mod hyperram;
mod indirect;
mod macronix;
mod mapped_writes;
mod memory_mapped;
mod octal;
mod polling;
mod program;
mod psram;
mod signals;
mod wide;

/// RM0456 rev 7 table 6.
const OCTOSPI1: u32 = 0x420D_1400;
const GPIOA: u32 = 0x4202_0000;
const GPIOB: u32 = 0x4202_0400;
const GPIOC: u32 = 0x4202_0800;
/// RCC_AHB2ENR1 and RCC_AHB2ENR2 (sections 11.8.31 and 11.8.32).
const AHB2ENR1: u32 = 0x4602_0C8C;
const AHB2ENR2: u32 = 0x4602_0C90;
const OCTOSPI1EN: u32 = 1 << 4;
/// The window of OCTOSPI1.
pub const WINDOW: u32 = WINDOWS[0];
/// Its delay block, table 6.
pub const DLYBOS1: u32 = 0x420C_F000;
/// OCTOSPI1's interrupt: section 22 table 186.
const IRQ: u32 = 76;

/// The mailbox of [`READER`] in SRAM1: a count of reads, their size, the
/// addresses and what they gave.
const MAILBOX: u32 = 0x2000_0800;
const ADDRESSES: u32 = MAILBOX + 0x10;
const RESULTS: u32 = MAILBOX + 0x100;

/// Read bytes, halfwords or words, with a size of 0 to 2, from a list of
/// addresses whenever the count is set, and clear it.
pub const READER: &[u8] = thumb_asm!(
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
        ldr r3, [r7, #4]
        add r1, r7, #0x10
        add r2, r7, #0x100
    2:
        ldr r4, [r1], #4
        cmp r3, #1
        blt 3f
        beq 4f
        ldr r5, [r4]
        b 5f
    3:
        ldrb r5, [r4]
        b 5f
    4:
        ldrh r5, [r4]
    5:
        str r5, [r2], #4
        subs r0, #1
        bne 2b
        str r0, [r7]
        b 1b
    "
);

/// The format of a command: the lines of its phases, 0 without one.
pub const fn ccr(instruction: u32, address: u32, data: u32) -> u32 {
    instruction | address << 8 | data << 24 | 2 << 12
}

/// The memory's size, 2 Mbytes, in OCTOSPI_DCR1.
pub const SIZED: u32 = 20 << 16;

pub struct Bench {
    pub mcu: Standalone,
    pub flash: Flash,
    /// The test bench, which drives the board from outside the chip.
    bench: ComponentId,
    ncs: NetId,
    clk: NetId,
    io: [NetId; 4],
}

/// The bytes of the memory: each tells its address.
pub fn image() -> Vec<u8> {
    (0..SIZE as u32).map(|address| (address ^ address >> 8 ^ 0x5A) as u8).collect()
}

/// The word at `address` of [`image`].
pub fn word(address: u32) -> u32 {
    let address = address as usize;
    u32::from_le_bytes(image()[address..address + 4].try_into().unwrap())
}

/// The board, with OCTOSPI1 clocked, on its pins and enabled for a memory of 2
/// Mbytes, with CLK at 2 MHz.
pub fn bench() -> Bench {
    let mut b = board(chip(READER));
    b.set(reg::DCR1, SIZED).set(reg::DCR2, 1).set(reg::CR, EN);
    b
}

/// The chip with `elf` in its flash.
pub fn chip(elf: &[u8]) -> Standalone {
    chip_of(device(), elf)
}

/// The same of `device`.
fn chip_of(device: &'static Description, elf: &[u8]) -> Standalone {
    built(Config::new(device), elf)
}

/// The chip with its option TZEN at `tzen`.
pub fn chip_with(elf: &[u8], tzen: u32) -> Standalone {
    built(Config::new(device()).option("TZEN", tzen), elf)
}

fn built(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// The board with `mcu` and the memory, with OCTOSPI1 clocked and on its pins.
pub fn board(mcu: Standalone) -> Bench {
    board_of(mcu, &image())
}

/// The same with `image` in the memory.
pub fn board_of(mcu: Standalone, image: &[u8]) -> Bench {
    let mut b = wired_of(mcu, image, true);
    // Past tVSL and tPUW of the memory.
    b.pass(Time::from_ms(6)).connect();
    b
}

/// The same with nothing on the pins of OCTOSPI1.
fn bare(mcu: Standalone) -> Bench {
    let mut b = wired_of(mcu, &image(), false);
    b.connect();
    b
}

impl Bench {
    /// Clock OCTOSPI1, and have it on its pins.
    fn connect(&mut self) {
        let b = self;
        b.or(AHB2ENR1, 0b11).or(AHB2ENR2, OCTOSPI1EN);
        b.poke(GPIOA + 0x20, 0xAA00_AA00).poke(GPIOB + 0x20, 0xAA);
        let moder = [GPIOA, GPIOB].map(|port| b.peek(port));
        b.poke(GPIOA, moder[0] & !0xF0F0 | 0xA0A0).poke(GPIOB, moder[1] & !0xF | 0xA);
    }

    /// Have IO4 to IO7 on PC1, PC2, PC3 and PC0, and DQS on PA1: AF10, and AF3
    /// for PC0 (DS14216 rev 5 tables 27 and 28).
    fn upper_connect(&mut self) {
        let b = self;
        b.or(AHB2ENR1, 0b111);
        let moder = [GPIOA, GPIOC].map(|port| b.peek(port));
        b.or(GPIOA + 0x20, 0xA0).poke(GPIOA, moder[0] & !0xC | 0x8);
        b.poke(GPIOC + 0x20, 0xAAA3).poke(GPIOC, moder[1] & !0xFF | 0xAA);
    }
}

/// The board with `mcu` and the memory, as after a reset.
fn wired(mcu: Standalone) -> Bench {
    wired_of(mcu, &image(), true)
}

/// The same with `image` in the memory, whose pins are elsewhere if it is not
/// `connected`.
fn wired_of(mut mcu: Standalone, image: &[u8], connected: bool) -> Bench {
    let [ncs, clk, io0, io1, io2, io3] =
        ["PA2", "PA3", "PB1", "PB0", "PA7", "PA6"].map(|pin| mcu.pad(pin).unwrap());
    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let u2 = sim.component_add("U2", Some("W25Q16JV"));
    sim.rails_set(u2, rails);
    let lines = if connected {
        [ncs, clk, io0, io1, io2, io3]
    } else {
        ["CS", "CLK", "DI", "DO", "WP", "HOLD"].map(|name| {
            let net = sim.net_add(name);
            let driver = sim.build(bench).driver_add(net, INTERNAL);
            sim.drive(driver, if name == "CLK" { Drive::PullDown } else { Drive::PullUp });
            net
        })
    };
    let [cs, sck, di, r#do, wp, hold] = lines;
    let pins = w25q16jv::Pins { cs, clk: sck, di, r#do, wp, hold };
    let timing = w25q16jv::Timing::MAX_3V0;
    let flash = w25q16jv::add(&mut sim.build(u2), pins, Part::Iq, timing, image);
    let pull = sim.build(bench).driver_add(ncs, INTERNAL);
    sim.drive(pull, Drive::PullUp);
    Bench { mcu, flash, bench, ncs, clk, io: [io0, io1, io2, io3] }
}

/// What a model refused, or left undefined, with `fault`.
pub fn what(fault: Fault) -> String {
    match fault {
        Fault::Component {
            fault:
                ComponentFault::Peripheral {
                    fault:
                        PeripheralFault::Unmodelled { what } | PeripheralFault::Undefined { what },
                    ..
                },
            ..
        } => what.into(),
        fault => panic!("{fault:?}"),
    }
}

/// The kind of the finding that stopped the run, and what it says.
pub fn finding(fault: Fault) -> (FindingKind, String) {
    match fault {
        Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. } => {
            (kind, by.to_string())
        }
        fault => panic!("{fault:?}"),
    }
}

/// A cycle of the line-length procedure of RM0456 rev 7 section 32.4.4 for the
/// delay block at `block`, while its clock runs. Returns UNIT and the number of
/// unit delays that span a period of the clock. The block is on after it, with
/// its output off.
pub fn line_measure(mcu: &mut Standalone, block: u32) -> (u32, u32) {
    let (cr, cfgr) = (block + dlyb::reg::CR, block + dlyb::reg::CFGR);
    mcu.write(cr, Size::Word, DEN).unwrap();
    mcu.write(cr, Size::Word, DEN | SEN).unwrap();
    for unit in 0..128 {
        mcu.write(cfgr, Size::Word, unit << 8 | 12).unwrap();
        let mut length = 0;
        for _ in 0..100 {
            length = mcu.read(cfgr, Size::Word).unwrap();
            if length & LNGF != 0 {
                break;
            }
            pass(mcu, Time::from_ns(10));
        }
        assert_ne!(length & LNGF, 0, "UNIT {unit}");
        let length = (length & LNG) >> 16;
        if length & 0x7FF != 0 && length & 0xC00 != 0xC00 {
            return (unit, (length & 0x7FF).ilog2());
        }
    }
    panic!("no length");
}

impl Bench {
    /// Have the delay block span a period of CLK, and delay by its phase
    /// `phase`, as firmware does before it uses a memory.
    pub fn delay_set(&mut self, phase: u32) -> (u32, u32) {
        let dcr1 = self.get(reg::DCR1);
        self.set(reg::DCR1, dcr1 | FRCK);
        let (unit, units) = line_measure(&mut self.mcu, DLYBOS1);
        let cr = self.get(reg::CR);
        self.set(reg::CR, cr | ABORT).complete().set(reg::DCR1, dcr1);
        self.poke(DLYBOS1 + dlyb::reg::CFGR, unit << 8 | phase).poke(DLYBOS1, DEN);
        (unit, units)
    }

    pub fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    pub fn peek(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    pub fn or(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.peek(addr);
        self.poke(addr, value | bits)
    }

    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(OCTOSPI1 + offset, Size::Word, value)
    }

    pub fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    pub fn get(&mut self, offset: u32) -> u32 {
        self.peek(OCTOSPI1 + offset)
    }

    /// What the model refuses in writing `value` to a register.
    pub fn refused(&mut self, offset: u32, value: u32) -> String {
        what(self.write(offset, value).unwrap_err())
    }

    pub fn data_send(&mut self, bytes: &[u8]) -> &mut Self {
        for &byte in bytes {
            self.mcu.write(OCTOSPI1 + reg::DR, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    /// Take `count` bytes from the FIFO, as they come.
    pub fn data_take(&mut self, count: usize) -> Vec<u8> {
        let take = |_| {
            self.until(FTF);
            self.mcu.read(OCTOSPI1 + reg::DR, Size::Byte).unwrap() as u8
        };
        (0..count).map(take).collect()
    }

    pub fn mode(&mut self, mode: u32) -> &mut Self {
        let cr = self.get(reg::CR) & !FMODE;
        self.set(reg::CR, cr | mode << 28)
    }

    /// Set the format, and OCTOSPI_TCR.
    pub fn format(&mut self, ccr: u32, tcr: u32) -> &mut Self {
        self.set(reg::CCR, ccr).set(reg::TCR, tcr)
    }

    /// Send an instruction alone, and wait until it is through.
    pub fn instruct(&mut self, instruction: u32) -> &mut Self {
        self.mode(INDIRECT_WRITE).format(ccr(1, 0, 0), 0).set(reg::IR, instruction);
        self.complete()
    }

    /// Wait for TCF, and clear it.
    #[track_caller]
    pub fn complete(&mut self) -> &mut Self {
        self.until(TCF);
        self.set(reg::FCR, TCF)
    }

    pub fn pass(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    /// Let `time` pass, and return the fault that stops the run.
    #[track_caller]
    pub fn stops(&mut self, time: Time) -> Fault {
        let until = self.mcu.sim.now() + time;
        self.mcu.advance_to(until).unwrap_err()
    }

    /// Wait until OCTOSPI_SR has one of `flags`.
    #[track_caller]
    pub fn until(&mut self, flags: u32) -> &mut Self {
        for _ in 0..10_000 {
            if self.get(reg::SR) & flags != 0 {
                return self;
            }
            self.pass(Time::from_ns(250));
        }
        panic!("OCTOSPI_SR is {:#x}", self.get(reg::SR));
    }

    /// Have the core read the memory at `addresses` in accesses of `size`, and
    /// return what it got.
    #[track_caller]
    pub fn reads(&mut self, size: Size, addresses: &[u32]) -> Vec<u32> {
        self.reads_start(size, addresses);
        for _ in 0..2_000 {
            if self.peek(MAILBOX) == 0 {
                return self.results(addresses.len());
            }
            self.pass(Time::from_us(1));
        }
        panic!("the core still waits, with OCTOSPI_SR at {:#x}", self.get(reg::SR));
    }

    pub fn reads_start(&mut self, size: Size, addresses: &[u32]) {
        for (index, address) in (0..).zip(addresses) {
            self.poke(ADDRESSES + 4 * index, WINDOW.wrapping_add(*address));
        }
        self.poke(MAILBOX + 4, size.bytes().ilog2()).poke(MAILBOX, addresses.len() as u32);
    }

    pub fn results(&mut self, count: usize) -> Vec<u32> {
        (0..count as u32).map(|index| self.peek(RESULTS + 4 * index)).collect()
    }

    pub fn now(&self) -> Time {
        self.mcu.sim.now()
    }

    /// When `net` changed after `from`, in cycles of the kernel clock after it,
    /// with its new levels.
    pub fn edges(&self, net: NetId, from: Time) -> Vec<(u64, Level)> {
        let history = self.mcu.nets().history(net).iter();
        let after = history.filter(|&&(time, _)| time > from);
        after.map(|&(time, level)| ((time - from).as_ps() / 250_000, level)).collect()
    }

    /// The level of each of IO0 to IO3 at the rising edges of CLK after `from`.
    pub fn sampled(&self, from: Time) -> Vec<[Level; 4]> {
        let nets = self.mcu.nets();
        let rises = nets.history(self.clk).iter().filter(|&&(_, level)| level == Level::High);
        let rises = rises.filter(|&&(time, _)| time > from);
        rises.map(|&(time, _)| self.io.map(|line| nets.level_at(line, time))).collect()
    }

    /// How often NCS fell after `from`.
    pub fn commands(&self, from: Time) -> usize {
        self.edges(self.ncs, from).iter().filter(|edge| edge.1 == Level::Low).count()
    }

    pub fn interrupt(&mut self) -> bool {
        self.pass(Time::from_us(1));
        self.mcu.chip.io.interrupts(self.mcu.cycles()).contains(IRQ)
    }

    pub fn clean(&self) {
        assert!(self.mcu.sim.findings().is_empty(), "{:?}", self.mcu.sim.findings());
    }
}

/// The highest `count` bits of `values`, as the levels of a line would have
/// them.
fn bits(levels: impl IntoIterator<Item = Level>) -> u64 {
    levels.into_iter().fold(0, |bits, level| match level {
        Level::High => bits << 1 | 1,
        Level::Low => bits << 1,
        level => panic!("{level:?}"),
    })
}

/// RM0456 rev 7 section 28.7: the registers and the bits that they have.
#[test]
fn the_registers_hold_what_is_written_and_refuse_reserved_bits() {
    let mut b = bench();
    b.set(reg::CR, 0);
    for (offset, bits) in STORED {
        let bits = if offset == reg::DCR1 { bits & !FRCK } else { bits };
        b.set(offset, bits);
        assert_eq!(b.get(offset), bits, "{offset:#x}");
        b.set(offset, 0);
        if bits != u32::MAX && offset != reg::DCR1 {
            assert_eq!(b.refused(offset, !bits), RESERVED, "{offset:#x}");
        }
    }
    // MAXTRAN has a reserved bit above it in OCTOSPI_DCR3, and so on.
    for (offset, bit) in [(reg::CR, 1 << 4), (reg::CR, 1 << 21), (reg::DCR1, 1 << 27)] {
        assert_eq!(b.refused(offset, bit), RESERVED, "{offset:#x}");
    }
    assert_eq!(b.refused(reg::FCR, 1 << 2), RESERVED);
    b.set(reg::SR, u32::MAX);
    assert_eq!(b.get(reg::FCR), 0);
}

/// RM0456 rev 7 section 28.7.10: "A byte read must read DATA[7:0] and a
/// half-word read must read DATA[15:0]." The other registers take words, as no
/// document has them take less.
#[test]
fn a_narrow_access_is_for_the_lowest_byte_of_the_data_register() {
    let mut b = bench();
    let write = |b: &mut Bench, offset, size| b.mcu.write(OCTOSPI1 + offset, size, 0);
    assert_eq!(what(write(&mut b, reg::CR, Size::Half).unwrap_err()), NARROW);
    let what = what(write(&mut b, reg::DR + 1, Size::Byte).unwrap_err());
    assert!(what.contains("aligned to the bottom"), "{what}");
}

/// Without its clock enabled in RCC, it has no registers.
#[test]
fn the_registers_need_the_clock() {
    let mut b = bench();
    b.poke(AHB2ENR2, 0);
    let fault = b.mcu.read(OCTOSPI1, Size::Word).unwrap_err();
    assert_eq!(what(fault), "an OCTOSPI or HSPI with its clock disabled in RCC");
}

/// What the model does not have is refused as a command starts, by name.
#[test]
fn a_command_refuses_what_has_no_model() {
    let read = ccr(1, 0, 1);
    for (offset, value, expected) in [
        (reg::DCR1, SIZED | 3 << 24, "Macronix RAM"),
        (reg::DCR1, SIZED | 6 << 24, "reserved memory type"),
        (reg::CR, EN | 1 << 28 | DMM, "DMM"),
        (reg::CR, EN | 1 << 28 | MSEL, "MSEL"),
        (reg::CCR, read | DQSE, "DQSE"),
        (reg::CCR, read | DDTR | DQSE, "DQSE"),
        (reg::CCR, ccr(1, 0, 4) | DQSE, "without a dummy cycle"),
        (reg::DCR2, 0, "PRESCALER"),
        (reg::CCR, ccr(4, 0, 1) | IDTR, "odd number of bytes"),
        (reg::CCR, ccr(1, 0, 5), "reserved mode"),
        (reg::DLR, u32::MAX, "undefined length"),
        // Section 28.4.4: "there must be at least one dummy cycle when using
        // the dual-SPI, the quad-SPI, or the octal-SPI mode, to receive data".
        (reg::CCR, ccr(1, 0, 2), "without a dummy cycle"),
        (reg::CCR, ccr(1, 0, 4), "without a dummy cycle"),
        // "This configuration must be used only in indirect-write mode."
        (reg::CCR, ccr(1, 0, 0), "without a data phase"),
        // "in case of single-phase command, the only use case supported is
        // instruction-phase-only".
        (reg::CCR, ccr(0, 0, 1), "single phase"),
    ] {
        let mut b = bench();
        b.mode(INDIRECT_READ).format(read, 0).set(offset, value);
        let what = b.refused(reg::IR, 0x9F);
        assert!(what.contains(expected), "{offset:#x} {value:#x}: {what}");
    }
}

/// The same for what only a combination of settings asks for. Section 28.7.15
/// has SSHIFT not for data at double transfer rate.
#[test]
fn a_read_at_double_rate_refuses_what_has_no_model() {
    for (format, tcr, dcr1, expected) in [
        (ccr(1, 0, 1) | DDTR, SSHIFT | 4, SIZED, "SSHIFT"),
        (ccr(1, 0, 4) | DDTR, 4, SIZED | 1 << 24, "without DQS"),
        (ccr(1, 0, 4) | DQSE, 4, SIZED, "DQSE"),
        (ccr(1, 0, 3) | DDTR | DQSE, 4, SIZED, "DQSE"),
    ] {
        let mut b = bench();
        b.set(reg::DCR1, dcr1).mode(INDIRECT_READ).format(format, tcr);
        let what = b.refused(reg::IR, 0x9F);
        assert!(what.contains(expected), "{expected}: {what}");
    }
}

/// RM0456 rev 7 table 257: each flag has an enable for the interrupt.
#[test]
fn the_flags_request_the_interrupt_that_is_enabled() {
    let mut b = bench();
    // FTF is set, as the FIFO is empty in indirect-write mode.
    assert!(!b.interrupt());
    b.set(reg::CR, EN | FTIE);
    assert!(b.interrupt());
    b.set(reg::CR, EN | TCIE | TEIE | SMIE | TOIE);
    assert!(!b.interrupt());
    b.format(ccr(1, 0, 0), 0).set(reg::IR, 0x06).until(TCF);
    assert!(b.interrupt());
    b.set(reg::FCR, TCF);
    assert!(!b.interrupt());
    // An address beyond the memory.
    b.format(ccr(1, 1, 0), 0).set(reg::IR, 0x20).set(reg::AR, SIZE as u32);
    assert!(b.interrupt());
    b.set(reg::CR, EN | TCIE);
    assert!(!b.interrupt());
}

/// RCC_AHB2RSTR2's OCTOSPI1RST puts the registers back, and NCS high. Without
/// its clock a command stands still, which is a finding.
#[test]
fn a_reset_in_rcc_ends_a_command() {
    let mut b = bench();
    b.mode(INDIRECT_READ).format(ccr(1, 0, 1), 0).set(reg::DLR, 99).set(reg::IR, 0x9F);
    b.pass(Time::from_us(10));
    let (kind, by) = finding(b.mcu.write(AHB2ENR2, Size::Word, 0).unwrap_err());
    assert_eq!((kind, by.as_str()), (FindingKind::ClockStopped, BY));
    let mut b = bench();
    b.mode(INDIRECT_READ).format(ccr(1, 0, 1), 0).set(reg::DLR, 99).set(reg::IR, 0x9F);
    b.pass(Time::from_us(10));
    assert_eq!(b.mcu.nets().level(b.ncs), Level::Low);
    // RCC_AHB2RSTR2 (section 11.8.24).
    b.poke(0x4602_0C68, OCTOSPI1EN).poke(0x4602_0C68, 0).pass(Time::from_us(1));
    assert_eq!(b.mcu.nets().level(b.ncs), Level::High);
    assert_eq!((b.get(reg::CR), b.get(reg::SR), b.get(reg::CCR)), (0, 0, 0));
}
