//! HSPI1 on a whole STM32U599: RM0456 rev 7 chapter 30.
//!
//! Sections and tables without another document are those of RM0456 rev 7. The
//! tests of the OCTOSPI cover what both have in common.

use std::sync::{Arc, Mutex};

use microsim_core::sim::net::DriverId;
use microsim_core::sim::{TaskCx, first};
use microsim_parts::memory::w956x8mbya::{self, Refresh};

use super::super::hspi::{self, SIGNALS, WINDOW};
use super::mapped_writes::{ACCESSES, COUNT, LIST};
use super::*;
use crate::dma::u5::{self as dma, reg as dma_reg};
use crate::late::Delay;
use crate::rcc::u5::kernels::tests::select;
use crate::rcc::u5::pll::{FROM_MSIS, QEN, REN};
use crate::rcc::u5::pll_tests::to_160_mhz;
use crate::rcc::u5::{PLL2ON, PLL3ON, reg as rcc};
use crate::stm32u599;

/// Table 6.
const HSPI1: u32 = 0x420D_3400;
const GPIOH: u32 = 0x4202_1C00;
const GPIOI: u32 = 0x4202_2000;
const GPIOJ: u32 = 0x4202_2400;
const RCC: u32 = 0x4602_0C00;
/// HSPI1EN in RCC_AHB2ENR2, section 11.8.32, whose bit in RCC_AHB2RSTR2 resets
/// it (section 11.8.24).
const HSPI1EN: u32 = 1 << 12;
const AHB2RSTR2: u32 = RCC + 0x68;
/// HSPI1SEL in RCC_CCIPR2: section 11.8.48.
const HSPI1SEL: u32 = 0b11 << 22;
/// Table 186.
const IRQ: u32 = 131;

// The registers of section 30.7 that an OCTOSPI does not have.
const CALFCR: u32 = 0x210;
const CALMR: u32 = 0x218;
const CALSOR: u32 = 0x220;
const CALSIR: u32 = 0x228;

/// MTYP for AP Memory: section 30.7.2.
const AP_MEMORY: u32 = 0b110 << 24;
/// 1 Mbyte, the size of the memory here.
const SIZED: u32 = 19 << 16;
const SIZE: usize = 1 << 20;

/// The pins with AF8 that have the signals, in the order of [`SIGNALS`]:
/// DS13543 rev 3 table 28.
const PINS: [&str; 20] = [
    "PH9", "PI3", "PI2", "PI8", "PH10", "PH11", "PH12", "PH13", "PH14", "PH15", "PI0", "PI1",
    "PI9", "PI10", "PI11", "PI12", "PI13", "PI14", "PI15", "PJ0",
];

/// The instructions of [`Memory`], at single transfer rate, and its dummy
/// cycles.
const READ: u32 = 0x20;
const WRITE: u32 = 0xA0;
const DUMMIES: u32 = 5;

/// HSPI1 with [`Memory`] on its pins, or nothing.
struct Board {
    mcu: Standalone,
    /// The test bench, which drives the board from outside the chip.
    bench: ComponentId,
    /// In the order of [`SIGNALS`].
    nets: [NetId; 20],
    state: Arc<Mutex<State>>,
    /// HSPI_CCR's DMODE for the data.
    data: u32,
}

/// What the memory has seen and holds.
#[derive(Debug, Default)]
struct State {
    bytes: Vec<u8>,
    /// The instruction and the address of each command.
    commands: Vec<(u32, u32)>,
}

/// The chip of the tests, with its program.
fn chip_of(config: Config) -> Standalone {
    built(config, READER)
}

fn hspi_chip() -> Standalone {
    chip_of(Config::new(stm32u599::device()))
}

/// HSPI1 clocked and on its pins, with nothing else there.
fn bare_board(mut mcu: Standalone) -> Board {
    let nets = PINS.map(|pin| mcu.pad(pin).unwrap());
    let rails = mcu.rails;
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, rails);
    let pull = mcu.sim.build(bench).driver_add(nets[0], INTERNAL);
    mcu.sim.drive(pull, Drive::PullUp);
    let state = Arc::default();
    let mut b = Board { mcu, bench, nets, state, data: 5 };
    b.or(AHB2ENR1, 0b111 << 7).or(AHB2ENR2, HSPI1EN);
    b.poke(GPIOH + 0x24, 0x8888_8880).poke(GPIOI + 0x20, 0x0008_8888);
    b.poke(GPIOI + 0x24, 0x8888_8888).poke(GPIOJ + 0x20, 8);
    for (port, clear, set) in
        [(GPIOH, 0xFFFC_0000, 0xAAA8_0000), (GPIOI, 0xFFFF_03FF, 0xAAAA_02AA), (GPIOJ, 0b11, 0b10)]
    {
        let moder = b.peek(port);
        b.poke(port, moder & !clear | set);
    }
    b
}

/// With a memory on `lanes` times eight lines, and HSPI1 set up for it with its
/// kernel clock as CLK.
fn board_with(mcu: Standalone, lanes: usize) -> Board {
    board_skewed(mcu, lanes, Time::ZERO)
}

/// The same with the memory's data `skew` after DQS.
fn board_skewed(mcu: Standalone, lanes: usize, skew: Time) -> Board {
    let mut b = bare_board(mcu);
    b.state.lock().unwrap().bytes = (0..SIZE as u32).map(first_byte).collect();
    b.data = if lanes == 2 { 5 } else { 4 };
    let shared = Arc::clone(&b.state);
    let nets = b.nets;
    let mut sim = b.mcu.sim.build(b.bench);
    let drivers = nets.map(|net| sim.driver_add(net, INTERNAL));
    sim.spawn(move |cx| async move {
        Memory { cx, nets, drivers, lanes, skew, shared }.run().await;
    });
    b.set(reg::DCR1, SIZED | AP_MEMORY).set(reg::CR, EN);
    b
}

/// On 16 lines at 160 MHz.
fn fast() -> Board {
    board_with(to_160_mhz(hspi_chip()), 2)
}

/// The byte of the memory at `address`, as it starts.
fn first_byte(address: u32) -> u8 {
    (address ^ address >> 8 ^ address >> 13 ^ 0x5A) as u8
}

fn first_bytes(address: u32, count: u32) -> Vec<u8> {
    (address..address + count).map(first_byte).collect()
}

impl Board {
    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(HSPI1 + offset, Size::Word, value)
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
        self.write(offset, value).unwrap();
        self
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.peek(HSPI1 + offset)
    }

    fn refused(&mut self, offset: u32, value: u32) -> String {
        what(self.write(offset, value).unwrap_err())
    }

    fn pass(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    fn stops(&mut self, time: Time) -> Fault {
        let until = self.mcu.sim.now() + time;
        self.mcu.advance_to(until).unwrap_err()
    }

    #[track_caller]
    fn until(&mut self, flags: u32) -> &mut Self {
        for _ in 0..1_000 {
            if self.get(reg::SR) & flags != 0 {
                return self;
            }
            self.pass(Time::from_ns(250));
        }
        panic!("HSPI_SR is {:#x}", self.get(reg::SR));
    }

    #[track_caller]
    fn complete(&mut self) -> &mut Self {
        self.until(TCF).set(reg::FCR, TCF)
    }

    /// The format of the memory's commands, with the data masked or strobed.
    fn ccr(&self) -> u32 {
        4 | 4 << 8 | ADDTR | 0b11 << 12 | self.data << 24 | DDTR | DQSE
    }

    fn mode(&mut self, mode: u32) -> &mut Self {
        self.set(reg::CR, EN | mode << 28)
    }

    fn read_start(&mut self, address: u32, count: u32) -> &mut Self {
        let ccr = self.ccr();
        self.mode(INDIRECT_READ).set(reg::DLR, count - 1).set(reg::CCR, ccr);
        self.set(reg::TCR, DUMMIES).set(reg::IR, READ).set(reg::AR, address)
    }

    fn take(&mut self, count: u32) -> Vec<u8> {
        let take = |_| {
            self.until(FTF);
            self.mcu.read(HSPI1 + reg::DR, Size::Byte).unwrap() as u8
        };
        (0..count).map(take).collect()
    }

    fn read(&mut self, address: u32, count: u32) -> Vec<u8> {
        let bytes = self.read_start(address, count).take(count);
        self.complete();
        bytes
    }

    /// Write `bytes` with HSPI_CCR at `ccr`.
    fn write_as(&mut self, ccr: u32, address: u32, bytes: &[u8]) {
        self.mode(INDIRECT_WRITE).set(reg::DLR, bytes.len() as u32 - 1).set(reg::CCR, ccr);
        self.set(reg::TCR, DUMMIES).set(reg::IR, WRITE).set(reg::AR, address);
        for &byte in bytes {
            self.until(FTF);
            self.mcu.write(HSPI1 + reg::DR, Size::Byte, byte.into()).unwrap();
        }
        self.complete();
    }

    /// Map the memory for reads and writes.
    fn map(&mut self) -> &mut Self {
        let ccr = self.ccr();
        self.set(reg::CCR, ccr).set(reg::TCR, DUMMIES).set(reg::IR, READ);
        self.set(reg::WCCR, ccr).set(reg::WTCR, DUMMIES).set(reg::WIR, WRITE);
        self.mode(MEMORY_MAPPED)
    }

    /// Have the core, which runs [`ACCESSES`], store `value` in the window with
    /// a `kind` of 0 to 2, or load a word with 3. Returns the word.
    fn core_has(&mut self, kind: u32, address: u32, value: u32) -> u32 {
        self.poke(LIST, kind).poke(LIST + 4, WINDOW + address).poke(LIST + 8, value);
        self.poke(COUNT, 1).pass(Time::from_us(5));
        assert_eq!(self.peek(COUNT), 0, "the core still waits");
        self.peek(LIST + 8)
    }

    /// Send the instruction of a command that has nothing else.
    fn instruct(&mut self) -> &mut Self {
        self.mode(INDIRECT_WRITE).set(reg::CCR, 4).set(reg::TCR, 0).set(reg::IR, 0x06).complete()
    }

    fn held(&self, address: u32, count: usize) -> Vec<u8> {
        self.state.lock().unwrap().bytes[address as usize..][..count].to_vec()
    }

    fn seen(&mut self) -> Vec<(u32, u32)> {
        std::mem::take(&mut self.state.lock().unwrap().commands)
    }

    fn now(&self) -> Time {
        self.mcu.sim.now()
    }

    /// The changes of the signal `name` after `from`, in ps after it.
    fn changes(&self, name: &str, from: Time) -> Vec<(u64, Level)> {
        let index = SIGNALS.iter().position(|signal| signal.0 == name).unwrap();
        let history = self.mcu.nets().history(self.nets[index]).iter();
        let after = history.filter(|&&(time, _)| time > from);
        after.map(|&(time, level)| ((time - from).as_ps(), level)).collect()
    }

    fn clean(&self) {
        assert!(self.mcu.sim.findings().is_empty(), "{:?}", self.mcu.sim.findings());
    }

    /// The time between the rising edges of CLK as an instruction of four bytes
    /// goes out.
    fn period(&mut self) -> Time {
        let from = self.now();
        self.mode(INDIRECT_WRITE)
            .set(reg::CCR, 4 | 0b11 << 4)
            .set(reg::TCR, 0)
            .set(reg::IR, 0)
            .complete();
        let changes = self.changes("CLK", from);
        let rises: Vec<_> = changes.iter().filter(|change| change.1 == Level::High).collect();
        assert_eq!(rises.len(), 4);
        Time::from_ps((rises[3].0 - rises[0].0) / 3)
    }
}

/// NCS rose.
struct Ended;

/// A stand-in for a PSRAM of AP Memory: the instruction at the first rising
/// edge, four bytes of address at double transfer rate, and data on eight or 16
/// lines with DQS. On 16 lines it takes the address of a word, whose bit 10 it
/// does not use, as figure 167 and section 30.7.2 have it.
struct Memory {
    cx: TaskCx,
    nets: [NetId; 20],
    drivers: [DriverId; 20],
    lanes: usize,
    skew: Time,
    shared: Arc<Mutex<State>>,
}

impl Memory {
    async fn run(&self) {
        loop {
            while self.cx.level(self.nets[0]) != Level::Low {
                self.cx.changed(self.nets[0]).await;
            }
            let _: Result<(), Ended> = self.command().await;
            while self.cx.level(self.nets[0]) == Level::Low {
                self.cx.changed(self.nets[0]).await;
            }
            for driver in self.drivers {
                self.cx.drive(driver, Drive::HighZ);
            }
        }
    }

    /// Wait for the next edge of CLK, or until it rises.
    async fn edge(&self, rises: bool) -> Result<(), Ended> {
        let [ncs, clk, ..] = self.nets;
        loop {
            let was = self.cx.level(clk);
            first([self.cx.changed(clk), self.cx.changed(ncs)]).await;
            if self.cx.level(ncs) != Level::Low {
                return Err(Ended);
            }
            let is = self.cx.level(clk);
            if is != was && (!rises || is == Level::High) {
                return Ok(());
            }
        }
    }

    /// The byte on the lines of `lane`, which have to be clear.
    fn sampled(&self, lane: usize) -> u8 {
        let lines = &self.nets[4 + 8 * lane..][..8];
        (0..).zip(lines).fold(0, |byte, (bit, &net)| match self.cx.level(net) {
            Level::High => byte | 1 << bit,
            Level::Low => byte,
            level => panic!("IO{} is {level:?} at {:?}", 8 * lane + bit, self.cx.now()),
        })
    }

    async fn command(&self) -> Result<(), Ended> {
        self.edge(true).await?;
        let instruction = self.sampled(0).into();
        let mut sent = 0;
        self.edge(true).await?;
        for n in 0..4 {
            if n > 0 {
                self.edge(false).await?;
            }
            sent = sent << 8 | u32::from(self.sampled(0));
        }
        self.shared.lock().unwrap().commands.push((instruction, sent));
        let address = match self.lanes {
            2 => (sent & 0x3FF | sent >> 11 << 10) << 1,
            _ => sent,
        };
        for _ in 0..DUMMIES {
            self.edge(true).await?;
        }
        if instruction == READ { self.read(address).await } else { self.write(address).await }
    }

    async fn write(&self, address: u32) -> Result<(), Ended> {
        assert!(address.is_multiple_of(2 * self.lanes as u32), "{address:#x}");
        self.edge(true).await?;
        for at in (address as usize..).step_by(self.lanes) {
            for lane in 0..self.lanes {
                match self.cx.level(self.nets[2 + lane]) {
                    // The memory leaves the byte out.
                    Level::High => continue,
                    // It floats without DQSE.
                    Level::Low | Level::Floating => {}
                    level => panic!("DQS{lane} is {level:?} at {:?}", self.cx.now()),
                }
                self.shared.lock().unwrap().bytes[at + lane] = self.sampled(lane);
            }
            self.edge(false).await?;
        }
        Ok(())
    }

    async fn read(&self, address: u32) -> Result<(), Ended> {
        let strobe = |drive| (0..self.lanes).for_each(|lane| self.drive(2 + lane, drive));
        strobe(Drive::Low);
        self.edge(true).await?;
        for (n, at) in (address as usize..).step_by(self.lanes).enumerate() {
            self.cx.delay(Time::from_ps(500)).await;
            if self.cx.level(self.nets[0]) != Level::Low {
                return Err(Ended);
            }
            strobe(if n % 2 == 0 { Drive::High } else { Drive::Low });
            if self.skew > Time::ZERO {
                self.cx.delay(self.skew).await;
            }
            for lane in 0..self.lanes {
                let byte = self.shared.lock().unwrap().bytes[(at + lane) % SIZE];
                for bit in 0..8 {
                    let drive = if byte >> bit & 1 != 0 { Drive::High } else { Drive::Low };
                    self.drive(4 + 8 * lane + bit, drive);
                }
            }
            self.edge(false).await?;
        }
        Ok(())
    }

    fn drive(&self, signal: usize, drive: Drive) {
        self.cx.drive(self.drivers[signal], drive);
    }
}

// ---- the registers ----

/// Section 30.7: the registers have the bits of an OCTOSPI's, but for DLYBYP,
/// MAXTRAN, SIOO and DHQC.
#[test]
fn the_registers_hold_what_is_written_and_refuse_reserved_bits() {
    let mut b = bare_board(hspi_chip());
    for (offset, bits) in STORED {
        let bits = match offset {
            reg::DCR1 => 0x071F_3F01,
            reg::DCR3 => 0x1F << 16,
            reg::CCR => FORMAT,
            reg::TCR | reg::WPTCR => SSHIFT | DCYC,
            _ => bits,
        };
        b.set(offset, bits);
        assert_eq!(b.get(offset), bits, "{offset:#x}");
        b.set(offset, 0);
    }
    for (offset, bit) in [
        (reg::CR, 1 << 14),
        (reg::DCR1, DLYBYP),
        (reg::DCR3, 1),
        (reg::CCR, SIOO),
        (reg::TCR, DHQC),
        (reg::WPTCR, DHQC),
    ] {
        assert_eq!(b.refused(offset, bit), RESERVED, "{offset:#x}");
    }
}

/// Section 30.7.1: FTHRES has six bits, and bit 30 "is mirrored in bit 7".
/// ES0553 rev 6 section 2.6.7: a write that leaves one of them set sets both.
#[test]
fn msel_is_mirrored_and_needs_both_bits_cleared() {
    const MIRRORED: u32 = 1 << 30 | MSEL;
    let mut b = bare_board(hspi_chip());
    for (value, expected) in [
        (0x3F << 8, 0x3F << 8),
        (1 << 30, MIRRORED),
        (1 << 7, MIRRORED),
        (1 << 31, 1 << 31),
        (0, 0),
    ] {
        assert_eq!(b.set(reg::CR, value).get(reg::CR), expected, "{value:#x}");
    }
}

/// Sections 30.7.28 to 30.7.31: the registers of the calibration are 0 after a
/// reset. Their values have a unit that no document gives.
#[test]
fn the_values_of_the_calibration_are_refused() {
    let mut b = board_with(hspi_chip(), 2);
    for offset in [CALFCR, CALMR, CALSOR, CALSIR] {
        assert_eq!(b.get(offset), 0, "{offset:#x}");
    }
    b.set(CALMR, 0);
    for offset in [CALMR, CALSOR, CALSIR] {
        assert!(b.refused(offset, 1).contains("setting a delay"), "{offset:#x}");
    }
    b.instruct();
    for offset in [CALFCR, CALSOR, CALSIR] {
        let fault = b.mcu.read(HSPI1 + offset, Size::Word).unwrap_err();
        assert!(what(fault).contains("calibration value"), "{offset:#x}");
    }
    // An OCTOSPI has none of them.
    let mut b = bench();
    assert!(b.mcu.read(OCTOSPI1 + CALFCR, Size::Word).is_err());
    assert!(b.write(CALMR, 0).is_err());
}

/// Table 186 and section 11.8.24: its interrupt, and its reset in RCC.
#[test]
fn it_has_an_interrupt_and_a_reset() {
    let mut b = board_with(hspi_chip(), 2);
    b.set(reg::CR, EN | TCIE).set(reg::CCR, 4).set(reg::IR, 0x06);
    b.until(TCF).pass(Time::from_us(1));
    assert!(b.mcu.chip.io.interrupts(b.mcu.cycles()).contains(IRQ));
    // While a command runs.
    b.set(reg::FCR, TCF).read_start(0, 200).pass(Time::from_us(3));
    assert_eq!(b.mcu.nets().level(b.nets[0]), Level::Low);
    b.poke(AHB2RSTR2, HSPI1EN).poke(AHB2RSTR2, 0).pass(Time::from_us(1));
    assert_eq!(b.mcu.nets().level(b.nets[0]), Level::High);
    assert_eq!((b.get(reg::CR), b.get(reg::SR), b.get(reg::CCR)), (0, 0, 0));
    // It works again.
    b.seen();
    b.set(reg::DCR1, SIZED | AP_MEMORY);
    assert_eq!(b.read(0x40, 8), first_bytes(0x40, 8));
    assert_eq!(b.seen(), [(READ, 0x20)]);
    b.clean();
}

// ---- the clock ----

/// Section 11.8.48: HSPI1SEL has SYSCLK, PLL1's output Q, PLL2's Q and PLL3's
/// R.
#[test]
fn hspi1sel_selects_the_kernel_clock() {
    let mut b = board_with(to_160_mhz(hspi_chip()), 2);
    b.set(reg::DCR2, 1);
    assert_eq!(b.period(), Time::from_ps(12_500));
    // PLL2's Q at 4 MHz × 50 / 2, and PLL3's R at 4 MHz × 40 / 4.
    b.poke(RCC + rcc::PLL2CFGR, FROM_MSIS | QEN).poke(RCC + rcc::PLL3CFGR, FROM_MSIS | REN);
    b.poke(RCC + rcc::PLL2DIVR, 1 << 24 | 1 << 16 | 1 << 9 | 49);
    b.poke(RCC + rcc::PLL3DIVR, 3 << 24 | 1 << 16 | 1 << 9 | 39);
    b.or(RCC + rcc::CR, PLL2ON | PLL3ON).or(RCC + rcc::PLL1CFGR, QEN);
    b.pass(Time::from_us(100));
    let divider = u64::from(b.peek(RCC + rcc::PLL1DIVR) >> 16 & 0x7F) + 1;
    for (value, period) in [(0b01, 6_250 * divider), (0b10, 20_000), (0b11, 50_000)] {
        select(&mut b.mcu, (0x90, HSPI1EN), rcc::CCIPR2, HSPI1SEL, value);
        assert_eq!(b.period(), Time::from_ps(period), "{value}");
    }
    b.clean();
}

/// Section 30.7.3: with PRESCALER at 0, "FCLK = FKERNEL, kernel clock used
/// directly as HSPI CLK (prescaler bypassed)". Section 30.4.20 has NCS fall a
/// cycle before CLK first rises, and rise a cycle after it rose last.
#[test]
fn the_kernel_clock_is_clk_without_a_prescaler() {
    for (mut b, period) in [(board_with(hspi_chip(), 2), 250_000), (fast(), 6_250)] {
        let from = b.now();
        b.instruct().pass(Time::from_ns(250));
        let (clk, ncs) = (b.changes("CLK", from), b.changes("NCS", from));
        let [(rise, Level::High), (fall, Level::Low)] = clk[..] else { panic!("{clk:?}") };
        let [(select, Level::Low), (deselect, Level::High)] = ncs[..] else { panic!("{ncs:?}") };
        assert_eq!([fall - rise, rise - select], [period / 2, period]);
        assert_eq!(deselect - rise, period);
        assert_eq!(b.period(), Time::from_ps(period));
        b.clean();
    }
}

/// Section 30.7.3: otherwise CLK is the kernel clock divided by PRESCALER + 1.
#[test]
fn the_prescaler_divides_the_kernel_clock() {
    let mut b = fast();
    for prescaler in [1, 2, 7, 255] {
        b.set(reg::DCR2, prescaler);
        assert_eq!(b.period().as_ps() / 6_250, u64::from(prescaler) + 1);
        assert_eq!(b.read(0x80, 16), first_bytes(0x80, 16), "{prescaler}");
    }
    b.clean();
}

/// Section 30.4.18: "the system clock (AHB clock) must be at least as fast as
/// the SPI clock".
#[test]
fn a_clk_faster_than_hclk_is_undefined() {
    let mut b = fast();
    // HPRE in RCC_CFGR2, section 11.8.5: HCLK at 80 MHz.
    b.or(RCC + rcc::CFGR2, 0b1000).pass(Time::from_us(5));
    b.set(reg::DCR2, 1).instruct();
    b.set(reg::DCR2, 0).set(reg::CCR, 4).set(reg::IR, 0x06);
    assert_eq!(what(b.stops(Time::from_us(1))), "an HSPI with a CLK faster than HCLK");
}

// ---- the data ----

/// Table 268: on 16 lines a cycle of CLK has four bytes, the first on IO0 to
/// IO7 and the second on IO8 to IO15 at its rising edge.
#[test]
fn sixteen_lines_have_four_bytes_in_a_cycle() {
    for (mcu, count) in [(hspi_chip(), 12), (to_160_mhz(hspi_chip()), 200)] {
        let mut b = board_with(mcu, 2);
        assert_eq!(b.read(0x100, count), first_bytes(0x100, count));
        let bytes: Vec<_> = (0..count as u8).map(|n| n.wrapping_mul(37)).collect();
        let from = b.now();
        let ccr = b.ccr();
        b.write_as(ccr, 0x2000, &bytes);
        assert_eq!(b.held(0x2000, bytes.len()), bytes);
        // A cycle for the instruction, two for the address, the dummy cycles
        // and the data.
        let rises = b.changes("CLK", from).iter().filter(|it| it.1 == Level::High).count();
        assert_eq!(rises as u32, 1 + 2 + DUMMIES + count / 4);
        assert_eq!(b.read(0x2000, count), bytes);
        b.clean();
    }
}

/// Section 30.4.5: with the data on eight lines, DQS0 is their strobe, and a
/// cycle has two bytes.
#[test]
fn eight_lines_have_two_bytes_in_a_cycle() {
    let mut b = board_with(to_160_mhz(hspi_chip()), 1);
    assert_eq!(b.read(0x102, 70), first_bytes(0x102, 70));
    let ccr = b.ccr();
    b.write_as(ccr, 0x2001, &[1, 2, 3, 4]);
    assert_eq!(b.held(0x2000, 6), [first_byte(0x2000), 1, 2, 3, 4, first_byte(0x2005)]);
    assert_eq!(b.seen(), [(READ, 0x102), (WRITE, 0x2000)]);
    b.clean();
}

/// Section 30.4.9: the FIFO has 64 bytes, after which a read stalls, and
/// FTHRES goes up to 64.
#[test]
fn the_fifo_has_64_bytes() {
    let mut b = fast();
    b.read_start(0, 128).pass(Time::from_us(2));
    assert_eq!(b.get(reg::SR), BUSY | FTF | 64 << 8);
    b.set(reg::CR, EN | INDIRECT_READ << 28 | 63 << 8);
    assert_eq!(b.get(reg::SR) & FTF, FTF);
    assert_eq!(b.mcu.read(HSPI1 + reg::DR, Size::Byte), Ok(first_byte(0).into()));
    assert_eq!(b.get(reg::SR) & FTF, 0);
    b.mode(INDIRECT_READ);
    assert_eq!(b.take(127), first_bytes(1, 127));
    b.complete();
    // FTF is set in a write while there is room for more than FTHRES bytes.
    let ccr = b.ccr();
    b.mode(INDIRECT_WRITE).set(reg::CCR, ccr).set(reg::DLR, 255);
    b.set(reg::TCR, DUMMIES).set(reg::IR, WRITE).set(reg::CR, EN | 63 << 8);
    assert_eq!(b.get(reg::SR) & FTF, FTF);
    b.clean();
}

/// Section 30.7.2: for AP Memory "the address bit [10] and above are shifted"
/// on 16 lines, whose addresses are those of words. ST's BSP and the memory's
/// columns of 1024 words agree.
#[test]
fn the_address_for_an_ap_memory_on_16_lines_leaves_out_bit_10() {
    let mut b = fast();
    for (address, sent) in
        [(0, 0), (4, 2), (0x7FC, 0x3FE), (0x800, 0x800), (0x1000, 0x1000), (0xF_F7FC, 0xFF3FE)]
    {
        assert_eq!(b.read(address, 4), first_bytes(address, 4), "{address:#x}");
        let expected = if address == 0xF_F7FC { hspi::word_address(address) } else { sent };
        assert_eq!(b.seen(), [(READ, expected)], "{address:#x}");
    }
    b.clean();
}

/// Table 268: on 16 lines "ADDR[1:0] is set to 0" and "DLR[1:0] is set to 11"
/// for a read, or a write without DQS. With DQS, a write leaves out the bytes
/// around with it.
#[test]
fn an_access_on_16_lines_is_of_whole_cycles() {
    let mut b = fast();
    b.read_start(0x106, 5).until(TCF);
    assert_eq!(b.get(reg::SR) >> 8, 8);
    assert_eq!(b.take(8), first_bytes(0x104, 8));
    b.set(reg::FCR, TCF);

    let ccr = b.ccr();
    b.write_as(ccr & !DQSE, 0x206, &[1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(b.held(0x204, 8), [1, 2, 3, 4, 5, 6, 7, 8]);
    b.write_as(ccr, 0x305, &[1, 2, 3]);
    let mut expected = first_bytes(0x304, 8);
    expected[1..4].copy_from_slice(&[1, 2, 3]);
    assert_eq!(b.held(0x304, 8), expected);
    b.clean();
}

/// Section 30.4.11 and table 6: its window is the 256 Mbytes from 0xA000_0000,
/// for reads and, with DQS as the mask, writes of any size.
#[test]
fn the_memory_is_in_the_window() {
    let chip = built(Config::new(stm32u599::device()), ACCESSES);
    let mut b = board_with(to_160_mhz(chip), 2);
    b.map();
    let word = |at| u32::from_le_bytes(first_bytes(at, 4).try_into().unwrap());
    for address in [0x40, 0x44, 0x1000] {
        assert_eq!(b.core_has(3, address, 0), word(address), "{address:#x}");
    }
    let mut expected = first_bytes(0x500, 16);
    // A byte, halfword or word, as its size is 0 to 2.
    for (offset, size, value) in
        [(0, 0, 0x11), (5, 0, 0x22), (6, 1, 0x4433), (8, 2, 0x8877_6655_u32), (15, 0, 0x99)]
    {
        b.core_has(size, 0x500 + offset, value);
        let bytes = 1 << size;
        expected[offset as usize..][..bytes].copy_from_slice(&value.to_le_bytes()[..bytes]);
    }
    // A read has the last write go out.
    let last = u32::from_le_bytes(expected[12..].try_into().unwrap());
    assert_eq!(b.core_has(3, 0x50C, 0), last);
    assert_eq!(b.held(0x500, 16), expected);
    b.clean();
    // Beyond the memory, and the window.
    assert!(b.mcu.read(WINDOW + SIZE as u32, Size::Word).is_err());
    assert!(b.mcu.read(WINDOW + WINDOW_SIZE, Size::Word).is_err());
}

/// Table 137: 114 is hspi1_dma.
#[test]
fn the_gpdma_moves_the_data() {
    let mut b = fast();
    b.or(0x4602_0C88, 1).read_start(0x800, 64);
    b.set(reg::CR, EN | INDIRECT_READ << 28 | DMAEN | 3 << 8);
    let base = 0x4002_0000;
    b.poke(base + dma_reg::TR1, dma::DINC | 2 | 2 << 16).poke(base + dma_reg::TR2, 114);
    b.poke(base + dma_reg::SAR, HSPI1 + reg::DR).poke(base + dma_reg::DAR, 0x2000_2000);
    b.poke(base + dma_reg::BR1, 64).poke(base + dma_reg::CR, dma::EN);
    b.until(TCF).pass(Time::from_us(5));
    let taken = (0..64).map(|at| b.mcu.read(0x2000_2000 + at, Size::Byte).unwrap() as u8);
    assert_eq!(taken.collect::<Vec<_>>(), first_bytes(0x800, 64));
    b.clean();
}

/// Section 30.4.6: on HyperBus it is as an OCTOSPI. DQS0 is RWDS. CLK runs on
/// for a cycle after the data, where this HyperRAM holds nothing that anyone
/// knows, and that is no finding.
#[test]
fn it_writes_and_reads_a_hyperram() {
    let mut b = bare_board(to_160_mhz(hspi_chip()));
    let nets = b.nets;
    let pins = w956x8mbya::Pins {
        cs: nets[0],
        ck: nets[1],
        dq: nets[4..12].try_into().unwrap(),
        rwds: nets[2],
        reset: b.mcu.sim.net_add("RESET"),
    };
    let rails = b.mcu.rails;
    let u3 = b.mcu.sim.component_add("U3", Some("W956A8MBYA"));
    b.mcu.sim.rails_set(u3, rails);
    let timing = w956x8mbya::Timing { refresh: Refresh::Never, ..w956x8mbya::Timing::STANDARD };
    w956x8mbya::add(&mut b.mcu.sim.build(u3), pins, timing);
    // 8 Mbytes, with CLK at 80 MHz.
    b.set(reg::DCR1, 22 << 16 | 0b100 << 24).set(reg::DCR2, 1).pass(Time::from_us(150));
    let ccr = 4 << 8 | ADDTR | 0b11 << 12 | 4 << 24 | DDTR | DQSE;
    b.set(reg::HLCR, 4 << 16 | 7 << 8).set(reg::CR, EN).set(reg::CCR, ccr);
    b.set(reg::DLR, 7).set(reg::AR, 0x1234);
    for byte in 1..=8 {
        b.mcu.write(HSPI1 + reg::DR, Size::Byte, byte).unwrap();
    }
    b.complete().mode(INDIRECT_READ).set(reg::AR, 0x1234);
    assert_eq!(b.take(8), [1, 2, 3, 4, 5, 6, 7, 8]);
    b.complete().clean();
}

// ---- the times ----

/// DS13543 rev 3 table 145: at double transfer rate the outputs are valid
/// tv(OUT) after an edge of CLK, which is t(CLK)/4 + 0.5 ns and at most 1.5 ns,
/// and hold for th(OUT), which is t(CLK)/4 - 1 ns.
#[test]
fn the_outputs_change_a_quarter_of_a_cycle_after_clk() {
    for (param, valid) in [(Param::Typical, 2_062), (Param::Maximum, 3_062)] {
        let config = Config::new(stm32u599::device()).param("tv(OUT)", param).unwrap();
        let mut b = board_with(to_160_mhz(chip_of(config)), 2);
        let ccr = b.ccr();
        b.write_as(ccr, 0, &[0, 0, 0xFF, 0xFF].repeat(8));
        let from = b.now();
        b.write_as(ccr, 0, &[0, 0, 0xFF, 0xFF].repeat(8));
        let edges = b.changes("CLK", from);
        let after = |time| time - edges.iter().rev().find(|edge| edge.0 <= time).unwrap().0;
        for line in ["IO0", "IO8"] {
            let changes = b.changes(line, from);
            let in_data = changes.iter().filter(|it| it.0 > edges[edges.len() - 16].0);
            let in_data: Vec<_> = in_data.collect();
            assert!(in_data.len() > 16, "{in_data:?}");
            for &&(time, level) in &in_data[..in_data.len() - 2] {
                let expected = if level == Level::Unknown { 562 } else { valid };
                assert!(after(time).abs_diff(expected) <= 1, "{line} {level:?} at {time}");
            }
        }
        b.clean();
    }
}

/// DS13543 rev 3 tables 144 and 145, which are the same but for range 4's: the
/// times of the outputs and of the data after DQS, by range and CLK.
#[test]
fn the_times_are_those_of_the_datasheet() {
    let valid = Time::from_ps(500);
    let [fast, slow] = [6_250, 40_000].map(Time::from_ps);
    for (range, period, is_undivided, outputs, strobe) in [
        (1, fast, true, [562, 2_062], [562, 2_062]),
        (1, slow, false, [9_000, 10_500], [9_000, 10_500]),
        // "(prescaler = 0) with F(CLK) < 50 MHz".
        (1, slow, true, [4_750, 6_500], [6_500, 6_000]),
        (4, slow, true, [8_000, 13_000], [0, 11_500]),
        (4, slow, false, [8_000, 13_000], [0, 11_500]),
    ] {
        let [hold, valid_at] = outputs.map(Time::from_ps);
        let delay = hspi::delay(range, period, is_undivided, valid);
        assert_eq!(delay, Delay { hold, valid: valid_at }, "{range} {period:?}");
        assert_eq!(hspi::strobe(range, period, is_undivided), strobe, "{range} {period:?}");
    }
    // Table 143: F(CLK).
    assert_eq!([1, 4].map(hspi::fastest), [160_000_000, 25_000_000]);
}

/// DS13543 rev 3 table 145: tsr(DQ) is 1 ns - t(CLK)/4, so the data may come
/// 0.56 ns after DQS at 160 MHz.
#[test]
fn data_that_come_too_late_after_dqs_are_a_finding() {
    let mcu = to_160_mhz(hspi_chip());
    let mut b = board_skewed(mcu, 2, Time::from_ps(550));
    assert_eq!(b.read(0x100, 32), first_bytes(0x100, 32));
    b.clean();
    let mcu = to_160_mhz(hspi_chip());
    let mut b = board_skewed(mcu, 2, Time::from_ps(600));
    b.read_start(0x100, 32);
    let (kind, by) = finding(b.stops(Time::from_us(1)));
    assert_eq!(kind, FindingKind::SetupTime);
    assert!(by.contains("HSPI"), "{by}");
}

// ---- what is refused ----

/// What the model does not have on the HSPI is refused by name.
#[test]
fn a_command_refuses_what_has_no_model() {
    let octal = 4 | 4 << 8 | 0b11 << 12 | 4 << 24;
    let wide = 4 | 4 << 8 | 0b11 << 12 | 5 << 24;
    for (dcr1, cr, ccr, expected) in [
        (AP_MEMORY, 0, wide | DQSE, "single transfer rate"),
        (0, 0, wide | DDTR | DQSE, "other than AP Memory's"),
        (1 << 24, 0, wide | DDTR | DQSE, "other than AP Memory's"),
        (AP_MEMORY, 0, wide | DDTR, "without DQS"),
        (AP_MEMORY, 0, octal | DDTR, "without DQS"),
        (0b100 << 24, 0, wide | DDTR | DQSE, "16 lines"),
        (7 << 24, 0, octal, "reserved memory type"),
        (AP_MEMORY, DMM, wide | DDTR | DQSE, "DMM"),
        (AP_MEMORY, 1 << 31, wide | DDTR | DQSE, "MSEL"),
        (AP_MEMORY, 0, octal & !(7 << 24) | 6 << 24, "reserved mode"),
    ] {
        let mut b = bare_board(hspi_chip());
        b.set(reg::DCR1, SIZED | dcr1).set(reg::CR, EN | INDIRECT_READ << 28 | cr);
        b.set(reg::CCR, ccr).set(reg::TCR, DUMMIES).set(reg::IR, READ);
        let what = b.refused(reg::AR, 0);
        assert!(what.contains(expected), "{expected}: {what}");
    }
    // An OCTOSPI has neither 16 lines nor AP Memory's type.
    for (dcr1, ccr, expected) in
        [(0, wide | DDTR | DQSE, "reserved mode"), (AP_MEMORY, octal, "reserved memory type")]
    {
        let mut b = bench();
        b.set(reg::DCR1, SIZED | dcr1).mode(INDIRECT_READ).format(ccr, 5).set(reg::IR, READ);
        let what = b.refused(reg::AR, 0);
        assert!(what.contains(expected), "{expected}: {what}");
    }
}

/// ES0553 rev 6 section 2.6.6: an indirect write beyond 256 Mbytes goes
/// elsewhere.
#[test]
fn an_indirect_write_beyond_256_mbytes_is_undefined() {
    for (address, bytes, is_refused) in
        [(0x1000_0000, 4, true), (0x0FFF_FFFC, 8, true), (0x0FFF_FFFC, 4, false)]
    {
        let mut b = board_with(hspi_chip(), 2);
        let ccr = b.ccr();
        b.set(reg::DCR1, 29 << 16 | AP_MEMORY).set(reg::DLR, bytes - 1).set(reg::CCR, ccr);
        b.set(reg::TCR, DUMMIES).set(reg::IR, WRITE).set(reg::AR, address);
        let result = b.write(reg::DR, 0);
        assert_eq!(result.is_err(), is_refused, "{address:#x}");
        if let Err(fault) = result {
            assert!(what(fault).contains("2.6.6"));
        }
    }
}

/// ES0553 rev 6 section 2.6.3: an address in HSPI_AR that is "not a multiple of
/// four" on 16 lines, and starts nothing before memory-mapped mode.
#[test]
fn a_misaligned_address_that_starts_nothing_is_an_erratum() {
    for (address, is_erratum) in [(0x102, true), (0x104, false)] {
        let mut b = board_with(hspi_chip(), 2);
        let ccr = b.ccr();
        b.set(reg::CCR, ccr).set(reg::AR, address).map();
        let result = b.mcu.write(WINDOW, Size::Word, 0);
        assert_eq!(result.is_err(), is_erratum, "{address:#x}");
        if let Err(fault) = result {
            assert_eq!(finding(fault).0, FindingKind::Erratum);
        }
    }
}
