//! I2C, the I²C interface of the PY32F030, as a controller: the PY32F030
//! Reference Manual V1.6 ("RM") chapter 25. Its registers are laid out as the
//! STM32F1's, not as the STM32G0's.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function generates the bus's START and STOP
//! conditions, the address and the bytes on the signals `<name>_SCL` and
//! `<name>_SDA`, which the GPIO ports route to pins in open-drain
//! alternate-function mode. It reads the lines back through `<name>_SCL_IN` and
//! `<name>_SDA_IN` (see [`microsim_stm32::input_signal`]).
//!
//! # Transfers
//!
//! Setting START sends a START from an idle bus, or a repeated START after the
//! byte under way, and sets SB (section 25.3.5.2). A read of I2C_SR1 and then a
//! write of the address to I2C_DR clears SB and sends the address. An ACK sets
//! ADDR, which a read of I2C_SR1 and then of I2C_SR2 clears, and a NACK sets
//! AF.
//!
//! Sending (section 25.3.5.4): once ADDR is clear, TxE is set while I2C_DR is
//! empty. The controller takes its byte as the last one has been acknowledged.
//! If there is none by then it sets BTF and holds SCL low. A NACK sets AF.
//!
//! Receiving (section 25.3.5.5): once ADDR is clear the controller reads a
//! byte, answers it with an ACK if ACK is set, and puts it in I2C_DR with RxNE
//! set. If the byte before is still there the new one stays in the shift
//! register, and the controller sets BTF and holds SCL low until I2C_DR is
//! read. With POS, ACK is for the byte after the one being received: the
//! controller takes ACK as ADDR is cleared for the first byte, and as it
//! answers a byte for the next.
//!
//! STOP and START act after the byte under way. After a NACK, received or sent,
//! the controller holds SCL low until one is set. A STOP clears MSL, BUSY and
//! STOP itself.
// TODO: check on hardware: that TxE rises as ADDR is cleared, that a controller
// that has sent a NACK waits for STOP or START, as its use with LAST suggests,
// instead of reading a byte more, and that RxNE rises after the ninth clock.
//!
//! # Timing
//!
//! SCL is low for tLOW from its fall, and high for tHIGH from its release, both
//! from I2C_CCR in periods of PCLK (section 25.5.7). TRISE cycles after the
//! release the controller looks at SCL. If it is still low, as when a target
//! stretches the clock, the high time stops counting until SCL rises (section
//! 25.3.5.1). It reads SDA then. After SCL falls, SDA changes 300 ns later, by
//! I2C_CR2's FREQ. tHIGH is also the hold time of a START and the set-up time
//! of a repeated START and of a STOP, and tLOW is the bus free time. When the
//! controller has held SCL low for software, SDA changes as it goes on, and SCL
//! rises as long after that as it does without a wait.
// TODO: measure on hardware what the manual does not say: when SDA changes after
// SCL falls, when it is read, and the times around START and STOP. 300 ns is
// the longest fall time of SCL in the I²C specification, which wants SDA to
// change after it (UM10204 rev 7.0, table 11, note 2). Not in the model: the
// delay of the analogue filters, 50 to 260 ns (Datasheet V1.8 table 5-34), and
// what the synchronisation of SCL adds.
//!
//! # Interrupts and DMA
//!
//! The interrupt is SB, ADDR or BTF with ITEVTEN, TxE or RxNE with ITEVTEN and
//! ITBUFEN, and AF with ITERREN (table 25-1), from the edge after the flag
//! rises.
//!
//! With DMAEN, TxE requests a write of I2C_DR on the signal `<name>_TX_DMA`,
//! and RxNE a read on `<name>_RX_DMA`, which SYSCFG routes to the DMA (see
//! [`crate::dma`]). With LAST too, a byte received while the DMA channel has
//! one item left is answered with a NACK (section 25.3.8).
//!
//! # Findings
//!
//! Writing I2C_CR1 while START or STOP is still set is a finding: the bit may
//! be set again (section 25.5.1, note). So is writing I2C_DR while TxE is
//! clear, which overwrites the byte in it (section 25.5.4, note 2).
//!
//! # Not modelled
//!
//! A fault when selected: PEC, setting START and STOP together, STOP or a
//! repeated START with a byte in I2C_DR that is still to go out, clearing PE
//! during a transfer, and an I2C_CR2 whose FREQ is not PCLK's frequency.
//!
//! Target mode is not modelled. I2C_OAR1, ENGC and NOSTRETCH are kept, as they
//! do nothing for a controller, and a START from another device while PE is set
//! is a fault. So is another device that pulls SCL low in the high period, or
//! SDA low while the controller sends a 1, which means arbitration.
// TODO: Puya's application note AN1065 V1.6 section 5 says that BUSY gets stuck
// after PF0 and PF1 are set up as SCL and SDA, until the module is reset. The
// model's BUSY is set only by the controller's own transfers. The note also has
// the DMA's addresses set before DMAEN, without saying what fails otherwise.
// The model works either way.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::dmamux::Requests;
use microsim_stm32::gate::Gate;
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

use crate::dma;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const OAR1: u32 = 0x08;
    pub const DR: u32 = 0x10;
    pub const SR1: u32 = 0x14;
    pub const SR2: u32 = 0x18;
    pub const CCR: u32 = 0x1C;
    pub const TRISE: u32 = 0x20;
}

// I2C_CR1, section 25.5.1.
pub const PE: u32 = 1 << 0;
pub const ENGC: u32 = 1 << 6;
pub const NOSTRETCH: u32 = 1 << 7;
pub const START: u32 = 1 << 8;
pub const STOP: u32 = 1 << 9;
pub const ACK: u32 = 1 << 10;
pub const POS: u32 = 1 << 11;
pub const SWRST: u32 = 1 << 15;

// I2C_CR2, section 25.5.2.
pub const FREQ: u32 = 0x3F;
pub const ITERREN: u32 = 1 << 8;
pub const ITEVTEN: u32 = 1 << 9;
pub const ITBUFEN: u32 = 1 << 10;
pub const DMAEN: u32 = 1 << 11;
pub const LAST: u32 = 1 << 12;

// I2C_SR1, section 25.5.5.
pub const SB: u32 = 1 << 0;
pub const ADDR: u32 = 1 << 1;
pub const BTF: u32 = 1 << 2;
pub const RXNE: u32 = 1 << 6;
pub const TXE: u32 = 1 << 7;
pub const AF: u32 = 1 << 10;

// I2C_SR2, section 25.5.6.
pub const MSL: u32 = 1 << 0;
pub const BUSY: u32 = 1 << 1;
pub const TRA: u32 = 1 << 2;

// I2C_CCR, section 25.5.7.
pub const CCR: u32 = 0xFFF;
pub const DUTY: u32 = 1 << 14;
pub const FS: u32 = 1 << 15;

/// The bits of each register that software can write, and the name of the fault
/// for the others.
const WRITABLE: &[(u32, u32, &str)] = &[
    (
        reg::CR1,
        PE | ENGC | NOSTRETCH | START | STOP | ACK | POS | SWRST,
        "a reserved bit of I2C_CR1",
    ),
    (reg::CR2, FREQ | ITERREN | ITEVTEN | ITBUFEN | DMAEN | LAST, "a reserved bit of I2C_CR2"),
    (reg::OAR1, 0xFE, "a reserved bit of I2C_OAR1"),
    (reg::DR, 0xFF, "a reserved bit of I2C_DR"),
    (reg::CCR, CCR | DUTY | FS, "a reserved bit of I2C_CCR"),
    (reg::TRISE, 0x3F, "a reserved bit of I2C_TRISE"),
];

/// The registers of the I2C, with the reset values of section 25.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OAR1", offset: reg::OAR1, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "TRISE", offset: reg::TRISE, reset: Some(0) },
];

/// The signals of the I2C.
pub const SIGNALS: &[(&str, Direction)] = &[("SCL", Direction::Both), ("SDA", Direction::Both)];

/// A line of the bus: the controller's driver on its signal, and the signal
/// that reads the pin back.
#[derive(Clone, Copy)]
struct Line {
    driver: DriverId,
    input: NetId,
}

/// Add an I2C interface, with its SCL and SDA signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let mut line = |signal: &str| {
        let signal = format!("{name}_{signal}");
        let output = cx.signal(&signal);
        let driver = cx.sim.add_driver(output, INTERNAL);
        Line { driver, input: cx.signal(&input_signal(&signal)) }
    };
    let (scl, sda) = (line("SCL"), line("SDA"));
    let &[irq] = description.interrupts.as_slice() else { panic!("the I2C has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        scl,
        sda,
        rx_request: dma::request(name, "RX"),
        requests: Requests::add(name, cx),
        state: State::default(),
        pclk: 1,
        enabled: 0,
        free_at: 0,
        requested_before: false,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Wait for START with PE set, and run the transfers that follow, until a STOP.
async fn behaviour(cx: Cx<Regs>) {
    let sda = cx.regs(|regs| regs.sda);
    loop {
        let mut controller = Controller::new(&cx);
        let result = if cx.regs(|regs| regs.state.cr1 & START != 0) {
            controller.run().await
        } else {
            first([cx.written(), cx.changed(sda.input)]).await;
            controller.watch()
        };
        // A reset released the lines. A fault stops the machine.
        if let Err(Stopped::Faulted) = result {
            std::future::pending::<()>().await;
        }
    }
}

/// Why the controller stopped short.
enum Stopped {
    /// SWRST was set, or PE was cleared before the START.
    Disabled,
    /// Something the model does not cover, now a fault.
    Faulted,
}

/// What follows a byte.
enum Next {
    Stop,
    RepeatedStart,
}

/// The controller during one run from START to STOP, with its times in cycles
/// of HCLK.
struct Controller<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the run began.
    enabled: u64,
    scl: Line,
    sda: Line,
    low: u64,
    high: u64,
    /// From the release of SCL to when the controller looks at it.
    rise: u64,
    /// From SCL's fall to a change of SDA.
    hold: u64,
    /// When the controller last pulled SCL low.
    low_at: u64,
}

impl<'a> Controller<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        cx.regs(|regs| {
            let state = &regs.state;
            let ccr = u64::from(state.ccr & CCR);
            let (low, high) = match (state.ccr & FS != 0, state.ccr & DUTY != 0) {
                (false, _) => (ccr, ccr),
                (true, false) => (2 * ccr, ccr),
                (true, true) => (16 * ccr, 9 * ccr),
            };
            let hold = (u64::from(state.cr2 & FREQ) * 300).div_ceil(1000);
            Controller {
                cx,
                enabled: regs.enabled,
                scl: regs.scl,
                sda: regs.sda,
                low: low * regs.pclk,
                high: high * regs.pclk,
                rise: u64::from(state.trise) * regs.pclk,
                hold: hold.min(low.saturating_sub(1)) * regs.pclk,
                low_at: 0,
            }
        })
    }

    /// Whether the I2C is still enabled, as when the run began.
    fn check(&self) -> Result<(), Stopped> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) {
            Ok(())
        } else {
            Err(Stopped::Disabled)
        }
    }

    fn fault(&self, what: &'static str) -> Stopped {
        self.cx.fault(PeripheralFault::Unmodelled { what });
        Stopped::Faulted
    }

    /// While the bus is idle: a START from another device is a fault, as it may
    /// address this one.
    fn watch(&self) -> Result<(), Stopped> {
        let (scl, sda) =
            self.cx.nets(|nets, _| (nets.level(self.scl.input), nets.level(self.sda.input)));
        let enabled = self.cx.regs(|regs| regs.state.cr1 & PE != 0);
        if enabled && scl == Level::High && sda == Level::Low {
            return Err(self.fault("I2C target mode: a START from another device while PE is set"));
        }
        Ok(())
    }

    /// Wait until `cycle`.
    async fn until(&self, cycle: u64) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            first([self.cx.until(cycle), self.cx.written()]).await;
        }
    }

    /// Wait until the registers say `done`, holding SCL low meanwhile.
    async fn stretch(&self, done: impl Fn(&State) -> bool) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.regs(|regs| done(&regs.state)) {
                return Ok(());
            }
            self.cx.written().await;
        }
    }

    /// Drive a line low, or release it high.
    fn drive(&self, line: Line, high: bool) {
        self.cx.drive(line.driver, if high { Drive::High } else { Drive::Low });
    }

    /// The level of a line now, as a bit. A floating line, as without a
    /// pull-up, or one at a level nobody knows is a finding, and stops the
    /// controller.
    fn level(&self, line: Line) -> Result<bool, Stopped> {
        let (level, time) =
            self.cx.nets(|nets, clock| (nets.level(line.input), clock.time_of_edge(self.cx.now())));
        match Finding::unclear_input(level, line.input, time, "an I2C controller") {
            Some(finding) => {
                self.cx.report(finding);
                Err(Stopped::Faulted)
            }
            None => Ok(level == Level::High),
        }
    }

    fn scl_low(&mut self) {
        self.drive(self.scl, false);
        self.low_at = self.cx.now();
    }

    /// Release SCL at the end of the low time, with SDA changed now, and look
    /// at it TRISE later. If a target still holds it low, wait for it to rise.
    /// Returns when the high time ends.
    async fn scl_high(&self) -> Result<u64, Stopped> {
        // After a wait for software SDA changes late, and has the same set-up
        // time as without one.
        let released = self.cx.now() + self.low - self.hold;
        self.until(released).await?;
        self.drive(self.scl, true);
        self.until(released + self.rise).await?;
        if self.level(self.scl)? {
            return Ok(released + self.high);
        }
        while !self.level(self.scl)? {
            first([self.cx.changed(self.scl.input), self.cx.written()]).await;
            self.check()?;
        }
        Ok(self.cx.now() + self.high - self.rise)
    }

    /// Keep SCL high until `until`, with SDA at `sda` once a change the
    /// controller made to it has come through, watching that nobody else pulls
    /// SCL low or changes SDA.
    async fn hold_high(&self, until: u64, sda: bool) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.now() >= until {
                return Ok(());
            }
            let changes = [self.cx.changed(self.scl.input), self.cx.changed(self.sda.input)];
            first(changes.into_iter().chain([self.cx.until(until)])).await;
            self.check()?;
            if !self.level(self.scl)? {
                return Err(self.fault(
                    "another device pulling SCL low in its high period, which only another \
                     I2C controller does",
                ));
            }
            if self.level(self.sda)? != sda {
                return Err(self.fault(
                    "another device changing SDA while SCL is high: a START or STOP, or \
                     arbitration with another I2C controller",
                ));
            }
        }
    }

    /// Change SDA in the low period.
    async fn set_sda(&self, high: bool) -> Result<(), Stopped> {
        self.until(self.low_at + self.hold).await?;
        self.drive(self.sda, high);
        Ok(())
    }

    /// One clock with SDA at `bit`, ending with SCL low again. Returns SDA as
    /// the controller read it.
    async fn clock(&mut self, bit: bool) -> Result<bool, Stopped> {
        self.set_sda(bit).await?;
        let end = self.scl_high().await?;
        let read = self.level(self.sda)?;
        self.hold_high(end, read).await?;
        self.scl_low();
        Ok(read)
    }

    /// Send a byte. Returns whether the target acknowledged it.
    async fn send(&mut self, byte: u8) -> Result<bool, Stopped> {
        for index in (0..8).rev() {
            let bit = byte >> index & 1 != 0;
            let read = self.clock(bit).await?;
            if bit && !read {
                return Err(self.fault(
                    "another device pulling SDA low while the I2C controller sends a 1, which \
                     is arbitration with another controller",
                ));
            }
        }
        Ok(!self.clock(true).await?)
    }

    /// Receive the eight bits of a byte.
    async fn receive(&mut self) -> Result<u8, Stopped> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.clock(true).await?);
        }
        Ok(byte)
    }

    /// Change the registers at the cycle being processed, keeping the interrupt
    /// request from before for it, and drive the DMA requests that the change
    /// sets or clears.
    fn change<T>(&self, change: impl FnOnce(&mut State) -> T) -> T {
        self.cx.access(|regs, bus| {
            let result = regs.noting(bus.cycle, |regs| change(&mut regs.state));
            regs.drive_requests(bus);
            result
        })
    }

    /// From START to STOP: the transfers that START and repeated STARTs begin.
    async fn run(&mut self) -> Result<(), Stopped> {
        if let Some(what) = self.cx.access(|regs, bus| regs.unusable(bus)) {
            return Err(self.fault(what));
        }
        self.start().await?;
        while let Next::RepeatedStart = self.transfer().await? {
            self.repeated_start().await?;
        }
        self.stop().await
    }

    /// A START from an idle bus, after the bus free time.
    async fn start(&mut self) -> Result<(), Stopped> {
        let free = self.cx.regs(|regs| regs.free_at) + self.low;
        self.until(free).await?;
        if !self.level(self.scl)? || !self.level(self.sda)? {
            return Err(self.fault("a START while another device holds the I2C bus"));
        }
        self.start_condition().await
    }

    /// A repeated START, from SCL low after the ninth clock.
    async fn repeated_start(&mut self) -> Result<(), Stopped> {
        self.set_sda(true).await?;
        let end = self.scl_high().await?;
        self.hold_high(end, true).await?;
        self.start_condition().await
    }

    /// SDA falls while SCL is high, and then SCL. Sets SB.
    async fn start_condition(&mut self) -> Result<(), Stopped> {
        self.drive(self.sda, false);
        self.change(|state| state.sr2 |= BUSY);
        self.hold_high(self.cx.now() + self.high, false).await?;
        self.scl_low();
        self.change(|state| {
            state.end_transfer();
            state.cr1 &= !START;
            state.sr1 |= SB;
            state.sr2 |= MSL;
        });
        Ok(())
    }

    /// A STOP, from SCL low after the ninth clock.
    async fn stop(&mut self) -> Result<(), Stopped> {
        self.set_sda(false).await?;
        let end = self.scl_high().await?;
        self.hold_high(end, false).await?;
        self.drive(self.sda, true);
        self.change(|state| {
            state.end_transfer();
            state.cr1 &= !STOP;
            state.sr1 &= !SB;
            state.sr2 &= !(MSL | BUSY);
        });
        let now = self.cx.now();
        self.cx.regs(|regs| regs.free_at = now);
        // The controller's own release of SDA is no news to `watch`.
        self.until(now + 1).await
    }

    /// The address that software writes for SB, and the bytes after it.
    async fn transfer(&mut self) -> Result<Next, Stopped> {
        self.stretch(|state| state.address.is_some() || state.cr1 & STOP != 0).await?;
        let Some(address) = self.change(|state| state.address.take()) else {
            return Ok(Next::Stop);
        };
        if !self.send(address).await? {
            return self.nacked().await;
        }
        let read = address & 1 != 0;
        self.change(|state| {
            state.sr1 |= ADDR;
            state.sr2 |= if read { 0 } else { TRA };
        });
        self.stretch(|state| state.sr1 & ADDR == 0).await?;
        if read { self.receive_bytes().await } else { self.send_bytes().await }
    }

    /// What START and STOP ask for after a byte, if either is set.
    fn next(&self) -> Result<Option<Next>, Stopped> {
        let (cr1, waiting) = self.cx.regs(|regs| (regs.state.cr1, regs.state.tx.is_some()));
        let next = if cr1 & STOP != 0 {
            Next::Stop
        } else if cr1 & START != 0 {
            Next::RepeatedStart
        } else {
            return Ok(None);
        };
        if waiting {
            return Err(self.fault("a STOP or START with a byte in I2C_DR still to be sent"));
        }
        Ok(Some(next))
    }

    /// Hold SCL low until START or STOP is set.
    async fn ended(&self) -> Result<Next, Stopped> {
        self.stretch(|state| state.cr1 & (START | STOP) != 0).await?;
        Ok(self.next()?.expect("START or STOP is set"))
    }

    /// A NACK received: AF, and what is in I2C_DR does not go out.
    async fn nacked(&self) -> Result<Next, Stopped> {
        self.change(|state| {
            state.sr1 |= AF;
            state.sending = false;
            state.tx = None;
        });
        self.ended().await
    }

    async fn send_bytes(&mut self) -> Result<Next, Stopped> {
        self.change(|state| state.sending = true);
        loop {
            self.stretch(|state| state.tx.is_some() || state.cr1 & (START | STOP) != 0).await?;
            if let Some(next) = self.next()? {
                return Ok(next);
            }
            let byte = self.change(|state| {
                state.sr1 &= !BTF;
                state.tx.take().expect("I2C_DR has a byte")
            });
            if !self.send(byte).await? {
                return self.nacked().await;
            }
            self.change(|state| {
                if state.tx.is_none() && state.cr1 & (START | STOP) == 0 {
                    state.sr1 |= BTF;
                }
            });
        }
    }

    async fn receive_bytes(&mut self) -> Result<Next, Stopped> {
        // What ACK said when the byte before was answered, for POS.
        let mut before = self.cx.regs(|regs| regs.state.cr1 & ACK != 0);
        loop {
            let byte = self.receive().await?;
            let acknowledge = self.cx.access(|regs, bus| {
                let now = regs.state.cr1 & ACK != 0;
                let ack = if regs.state.cr1 & POS != 0 { before } else { now };
                before = now;
                ack && !regs.last_by_dma(bus)
            });
            self.clock(!acknowledge).await?;
            let full = self.change(|state| {
                if state.sr1 & RXNE == 0 {
                    state.rx = byte;
                    state.sr1 |= RXNE;
                    return false;
                }
                state.shift = Some(byte);
                state.sr1 |= BTF;
                true
            });
            if full {
                self.stretch(|state| state.shift.is_none() || state.cr1 & (START | STOP) != 0)
                    .await?;
            }
            if let Some(next) = self.next()? {
                return Ok(next);
            }
            if !acknowledge {
                return self.ended().await;
            }
        }
    }
}

/// What a reset clears.
#[derive(Clone, Debug, Default)]
struct State {
    cr1: u32,
    cr2: u32,
    oar1: u32,
    ccr: u32,
    trise: u32,
    /// I2C_SR1, but for TxE: see [`State::sr1`].
    sr1: u32,
    sr2: u32,
    /// The address byte written to I2C_DR for SB.
    address: Option<u8>,
    /// The byte in I2C_DR that is to be sent.
    tx: Option<u8>,
    /// The last byte received into I2C_DR.
    rx: u8,
    /// A byte received while RxNE was set, still in the shift register.
    shift: Option<u8>,
    /// The controller is past the address of a transfer to a target.
    sending: bool,
    /// I2C_SR1 was read since SB was set: a write to I2C_DR clears SB.
    seen_sb: bool,
    /// I2C_SR1 was read with ADDR set: a read of I2C_SR2 clears ADDR.
    seen_addr: bool,
    /// The access before this one was a read of I2C_SR1, which has a read of
    /// I2C_SR2 clear ADDR too.
    after_sr1: bool,
}

impl State {
    fn sr1(&self) -> u32 {
        self.sr1 | if self.sending && self.tx.is_none() { TXE } else { 0 }
    }

    /// What a START or a STOP clears.
    fn end_transfer(&mut self) {
        self.sr1 &= !BTF;
        self.sr2 &= !TRA;
        self.sending = false;
        self.tx = None;
        self.seen_sb = false;
    }
}

/// The registers, and what the model needs beside them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    scl: Line,
    sda: Line,
    /// The number of the RX request in SYSCFG_CFGR3.
    rx_request: u32,
    requests: Requests,
    state: State,
    /// HCLK cycles per PCLK period, from when PE was set.
    pclk: u64,
    /// Counts PE being cleared and resets, so that a run of the controller can
    /// tell that one happened since it began.
    enabled: u64,
    /// When the controller last released SDA in a STOP.
    free_at: u64,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    requested_before: bool,
    changed_at: u64,
}

impl Regs {
    /// What keeps the controller from sending a START with these settings, if
    /// anything does.
    fn unusable(&self, cx: &BusCx) -> Option<&'static str> {
        let State { cr2, ccr, trise, .. } = self.state;
        // Section 25.5.2: FREQ "must be configured with the value of the APB
        // clock frequency". Puya's HAL rounds it down.
        // Not checked: the least FREQ, which is 4 MHz, or 12 MHz in fast mode,
        // in section 25.5.2, 2 or 4 MHz in section 25.3.5, and 2 or 9 MHz in
        // table 5-33 of the Datasheet V1.8.
        let pclk = cx.shared::<Shared>().clocks.hclk() / self.pclk;
        if pclk.abs_diff(u64::from(cr2 & FREQ) * 1_000_000) >= 1_000_000 {
            return Some("an I2C_CR2 FREQ that is not PCLK's frequency in MHz");
        }
        // Section 25.5.7, note 1.
        let (least, high) = match ccr & (FS | DUTY) {
            fast if fast == FS | DUTY => (1, 9 * (ccr & CCR)),
            _ => (4, ccr & CCR),
        };
        if ccr & CCR < least {
            return Some("an I2C_CCR below the least that section 25.5.7 allows");
        }
        // The high time could end before the controller looks at SCL.
        if trise >= high {
            return Some("an I2C_TRISE that is not below SCL's high time");
        }
        None
    }

    /// Whether LAST asks for a NACK for the byte being received: the DMA
    /// channel that reads I2C_DR has one item left.
    ///
    /// Section 25.3.8: "the DMA controller sends a hardware signal EOT_1, which
    /// corresponds to DMA transmission (byte number - 1). If the LAST bit is
    /// set in the I2C_CR2 register, the hardware will automatically send a NACK
    /// after sending the next byte after EOT_1."
    fn last_by_dma(&self, cx: &BusCx) -> bool {
        let routes = &cx.shared::<Shared>().dma;
        let serves =
            |x: usize| routes.enabled >> x & 1 != 0 && routes.lines[x] == Some(self.rx_request);
        self.state.cr2 & (LAST | DMAEN) == LAST | DMAEN
            && (0..routes.left.len()).any(|x| serves(x) && routes.left[x] == 1)
    }

    /// Drive the DMA requests that changed (section 25.3.8).
    fn drive_requests(&mut self, cx: &mut BusCx) {
        let sr1 = if self.state.cr2 & DMAEN != 0 { self.state.sr1() } else { 0 };
        for (driver, drive) in self.requests.changes([sr1 & TXE != 0, sr1 & RXNE != 0]) {
            cx.drive(driver, drive);
        }
    }

    // ---- interrupts ----

    /// Table 25-1.
    fn request(&self) -> bool {
        let (sr1, cr2) = (self.state.sr1(), self.state.cr2);
        let events =
            if cr2 & ITBUFEN != 0 { SB | ADDR | BTF | TXE | RXNE } else { SB | ADDR | BTF };
        (cr2 & ITEVTEN != 0 && sr1 & events != 0) || (cr2 & ITERREN != 0 && sr1 & AF != 0)
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.request();
        let result = change(self);
        if self.request() != before && self.changed_at != cycle {
            self.requested_before = before;
            self.changed_at = cycle;
        }
        result
    }

    // ---- registers ----

    fn read_register(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        let state = &mut self.state;
        let after_sr1 = std::mem::replace(&mut state.after_sr1, offset == reg::SR1);
        Ok(match offset {
            reg::CR1 => state.cr1,
            reg::CR2 => state.cr2,
            reg::OAR1 => state.oar1,
            reg::DR => {
                let byte = state.rx;
                // Section 25.5.5, RxNE: "When BTF is set, reading data does not
                // clear the RxNE bit because the data register is still full."
                match state.shift.take() {
                    Some(next) => state.rx = next,
                    None => state.sr1 &= !RXNE,
                }
                if !state.sending {
                    state.sr1 &= !BTF;
                }
                u32::from(byte)
            }
            reg::SR1 => {
                state.seen_addr |= state.sr1 & ADDR != 0;
                state.seen_sb |= state.sr1 & SB != 0;
                state.sr1()
            }
            reg::SR2 => {
                // Section 25.5.6: "Even if the ADDR flag is set after reading
                // the I2C_SR1 register, reading the I2C_SR2 register after
                // reading I2C_SR1 will clear the ADDR flag." That cannot be so
                // for any read of I2C_SR1 before: the interrupt handler of
                // Puya's HAL reads I2C_SR2 before I2C_SR1, and finds ADDR set
                // although it has read I2C_SR1 for SB.
                // TODO: check on hardware which accesses between the two reads
                // keep ADDR from being cleared.
                if state.seen_addr || after_sr1 {
                    state.sr1 &= !ADDR;
                    state.seen_addr = false;
                }
                state.sr2
            }
            reg::CCR => state.ccr,
            reg::TRISE => state.trise,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write_cr1(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if value & SWRST != 0 {
            self.enable(false, cx);
            self.state = State { cr1: SWRST, ..State::default() };
            return Ok(());
        }
        let old = self.state.cr1;
        let busy = self.state.sr2 & BUSY != 0;
        if value & (START | STOP) == START | STOP {
            return refuse("setting the I2C's START and STOP together");
        }
        if value & STOP != 0 && !busy {
            return refuse("setting STOP outside an I2C transfer");
        }
        if value & PE == 0 && busy {
            // Section 25.5.1, PE: "In master mode, this bit must never be
            // cleared until the communication has ended."
            return refuse("clearing PE during an I2C transfer");
        }
        if old & (START | STOP) != 0 {
            cx.report(Finding::busy(cx.time(), "I2C_CR1, written with START or STOP still set"));
        }
        if (old ^ value) & PE != 0 {
            self.enable(value & PE != 0, cx);
        }
        self.state.cr1 = value;
        if value & PE == 0 {
            // Section 25.5.1 and the flags of section 25.5.5: "cleared by
            // hardware when PE = 0".
            let State { cr1, cr2, oar1, ccr, trise, .. } = self.state;
            let cr1 = cr1 & !(START | STOP | ACK | POS);
            self.state = State { cr1, cr2, oar1, ccr, trise, ..State::default() };
        }
        Ok(())
    }

    /// PE set, or cleared by software or a reset: hold PCLK while it is set,
    /// and release the lines once it is not.
    fn enable(&mut self, on: bool, cx: &mut BusCx) {
        if on == (self.state.cr1 & PE != 0) {
            return;
        }
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.hold_pclk(on);
        shared.gates.hold(self.gate, on);
        self.pclk = shared.clocks.apb_divider();
        if !on {
            self.enabled += 1;
            cx.drive(self.scl.driver, Drive::HighZ);
            cx.drive(self.sda.driver, Drive::HighZ);
        }
    }

    fn write_dr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let state = &mut self.state;
        if state.sr1 & SB != 0 {
            if !state.seen_sb {
                return Err(PeripheralFault::Unmodelled {
                    what: "writing the address to I2C_DR without reading I2C_SR1 after SB was set",
                });
            }
            state.sr1 &= !SB;
            state.address = Some(value);
        } else if state.sending {
            if state.tx.is_some() {
                cx.report(Finding::busy(cx.time(), "I2C_DR, written with TxE clear"));
            }
            state.tx = Some(value);
        } else {
            return Err(PeripheralFault::Unmodelled {
                what: "writing I2C_DR other than for SB or TxE",
            });
        }
        Ok(())
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if let Some(&(.., what)) =
            WRITABLE.iter().find(|&&(at, bits, _)| at == offset && value & !bits != 0)
        {
            return refuse(what);
        }
        if self.state.cr1 & SWRST != 0 && offset != reg::CR1 {
            return refuse("writing an I2C register while SWRST is set");
        }
        let enabled = self.state.cr1 & PE != 0;
        let state = &mut self.state;
        state.after_sr1 = false;
        match offset {
            reg::CR1 => self.write_cr1(value, cx)?,
            reg::CR2 => {
                if enabled && (state.cr2 ^ value) & FREQ != 0 {
                    return refuse("changing I2C_CR2's FREQ while PE is set");
                }
                state.cr2 = value;
            }
            reg::OAR1 => state.oar1 = value,
            reg::DR => self.write_dr(value as u8, cx)?,
            // Section 25.5.5: AF is cleared by writing 0. The other flags of
            // the kind are never set, and the rest is read-only.
            reg::SR1 => state.sr1 &= value | !AF,
            reg::SR2 => {}
            // Sections 25.5.7 and 25.5.8: only "when PE = 0".
            reg::CCR if enabled && state.ccr != value => {
                return refuse("changing I2C_CCR while PE is set");
            }
            reg::TRISE if enabled && state.trise != value => {
                return refuse("changing I2C_TRISE while PE is set");
            }
            reg::CCR => state.ccr = value,
            reg::TRISE => state.trise = value,
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// The offset of the register an access is to.
    fn check_access(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an I2C interface with its clock disabled in RCC",
            });
        }
        let offset = addr - self.base;
        // Section 25.5: "Registers can be accessed half-word or word." The DMA
        // reaches I2C_DR with the size of its channel's PSIZE, which Puya's HAL
        // sets to a byte.
        // TODO: check on hardware what a byte access to another register does.
        if size == Size::Byte && offset != reg::DR {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte access to an I2C register other than DR",
            });
        }
        if offset & 3 != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to a reserved half of an I2C register",
            });
        }
        Ok(offset)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let result = self.check_access(addr, size, cx).and_then(|offset| {
            let cycle = cx.cycle;
            if matches!(offset, reg::DR | reg::SR2) {
                // The controller may be holding SCL low for this read.
                cx.wake();
            }
            self.noting(cycle, |regs| regs.read_register(offset))
        });
        self.drive_requests(cx);
        result
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let result = self.check_access(addr, size, cx).and_then(|offset| {
            let cycle = cx.cycle;
            self.noting(cycle, |regs| regs.write_register(offset, value, cx))
        });
        self.drive_requests(cx);
        result
    }
}

/// Each access drives the DMA requests that it changes.
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.request() } else { self.requested_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && (self.state.cr1 & START != 0 || self.state.sr2 & BUSY != 0) {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode during an I2C transfer, whose clock it stops",
            });
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().release(self.gate);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
