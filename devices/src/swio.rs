//! A debug probe on SWIO, the single wire of the debug interface of WCH's
//! QingKe V2 cores, such as the CH32V003's.
//!
//! It is as a WCH-LinkE is to the chip: QingKeV2 Debug Manual V1.0. It reads
//! and writes the registers of the chip's debug module with [`Probe::read`] and
//! [`Probe::write`]. With these it halts, resumes and resets the core, and
//! reads and writes registers and memory, by the processes of the manual's
//! tables 3-15 to 3-25. [`Terminal`] takes the text that firmware built with
//! ch32fun prints through the debug module.
//!
//! The probe pulls the wire up, and lets go of it between packets.

use std::fmt;

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time};

/// The electrical characteristics of the model's driver.
// TODO: the values of a WCH-LinkE.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

// The times of a bit, for the normal speed of an interface at 8 MHz, in the
// middle of the ranges of the manual's section 2.2. There a 1 is low for 125 to
// 500 ns, a 0 for 750 ns to 8 us, and both are high for 125 ns to 2 us after
// that. A high level of 2.25 us is a stop bit.
const LOW_1: Time = Time::from_ns(250);
const LOW_0: Time = Time::from_ns(1_250);
const HIGH: Time = Time::from_ns(500);
const STOP: Time = Time::from_us(4);
/// From the start of a bit of a read to when the probe looks at the wire, which
/// it lets go of after [`LOW_1`].
const SAMPLE: Time = Time::from_ns(625);
/// How long the chip may hold the wire low: the longest 0.
const HELD: Time = Time::from_us(8);

/// How long the terminal waits before it looks for text again.
const POLL: Time = Time::from_ms(1);

/// How long the probe waits for the core to do something. Nothing in the chip
/// takes as long.
const PATIENCE: Time = Time::from_ms(100);

// The registers that the probe uses, by the manual's tables 2-1 and 3-1.
const DATA0: u8 = 0x04;
const DATA1: u8 = 0x05;
const DMCONTROL: u8 = 0x10;
const DMSTATUS: u8 = 0x11;
const ABSTRACTCS: u8 = 0x16;
const COMMAND: u8 = 0x17;
const PROGBUF0: u8 = 0x20;
const CPBR: u8 = 0x7C;
const CFGR: u8 = 0x7D;
const SHDWCFGR: u8 = 0x7E;
/// The key of CFGR and SHDWCFGR, and the bit that turns on the chip's output.
const OUTPUT_ON: u32 = 0x5AA5_0400;
/// The bit of CPBR that says that the output is on.
const OUTPUT_IS_ON: u32 = 1 << 10;

// dmcontrol, table 3-4.
const DMACTIVE: u32 = 1 << 0;
const NDMRESET: u32 = 1 << 1;
const ACKHAVERESET: u32 = 1 << 28;
const RESUMEREQ: u32 = 1 << 30;
const HALTREQ: u32 = 1 << 31;

// dmstatus, table 3-5.
const HALTED: u32 = 0b11 << 8;
const RESUMED: u32 = 0b11 << 16;
const RESET: u32 = 0b11 << 18;

// abstractcs, table 3-7.
const CMDERR: u32 = 0b111 << 8;
const BUSY: u32 = 1 << 12;

// command, table 3-8: 32 bits.
const REGISTER_READ: u32 = 0x0022_0000;
const REGISTER_WRITE: u32 = 0x0023_0000;
const PROGRAM_RUN: u32 = 0x0004_0000;

/// The numbers of the core's registers, for [`Probe::register_read`] and
/// [`Probe::register_write`]. A CSR has its own number.
pub mod register {
    /// The register x0. The others follow it.
    pub const X0: u16 = 0x1000;
    /// The control and status of the debug mode, with single steps and
    /// breakpoints: the manual's table 3-12.
    pub const DCSR: u16 = 0x7B0;
    /// Where the core resumes.
    pub const DPC: u16 = 0x7B1;
}

/// Why a [`Probe`] could not do something.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// The chip does not answer, or something else holds the wire low.
    NoAnswer,
    /// The core has not done it in 100 ms.
    TimedOut,
    /// An abstract command ended with this error, which is abstractcs.CMDERR:
    /// 3 for an exception, and 4 if the core is not halted.
    Command(u8),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::NoAnswer => f.write_str("the chip does not answer on SWIO"),
            Error::TimedOut => f.write_str("the core took too long for the debug probe"),
            Error::Command(3) => f.write_str("an abstract command raised an exception"),
            Error::Command(4) => f.write_str("an abstract command while the core is not halted"),
            Error::Command(error) => write!(f, "an abstract command ended with error {error}"),
        }
    }
}

impl std::error::Error for Error {}

/// A debug probe. Its methods are for use inside tasks.
///
/// Those that do something with the core need [`Probe::attach`] before them.
#[derive(Clone)]
pub struct Probe {
    cx: TaskCx,
    swio: NetId,
    driver: DriverId,
}

impl Probe {
    /// Attach a probe to the net of the chip's SWIO pin.
    pub fn new(sim: &mut Builder, swio: NetId) -> Probe {
        let driver = sim.driver_add(swio, ELECTRICAL);
        sim.drive(driver, Drive::PullUp);
        Probe { cx: sim.cx(), swio, driver }
    }

    /// Set up the chip's interface and activate its debug module. Returns
    /// whether the chip answers.
    ///
    /// The chip sends nothing before this, so what is read has every bit set.
    pub async fn attach(&self) -> bool {
        self.write(SHDWCFGR, OUTPUT_ON).await;
        self.write(CFGR, OUTPUT_ON).await;
        let answers = |cpbr| cpbr != u32::MAX && cpbr & OUTPUT_IS_ON != 0;
        if !self.read(CPBR).await.is_some_and(answers) {
            return false;
        }
        self.write(DMCONTROL, 1).await;
        true
    }

    /// Write `value` to the register of the debug module, or of the interface,
    /// at `address`.
    pub async fn write(&self, address: u8, value: u32) {
        self.header_send(address, true).await;
        for bit in (0..32).rev() {
            self.bit_send(value >> bit & 1 != 0).await;
        }
        self.stop_send().await;
    }

    /// Read the register at `address`.
    ///
    /// A chip that does not answer, such as in Standby mode, leaves the wire
    /// high, which reads as all ones. Returns `None` if something else holds it
    /// low.
    pub async fn read(&self, address: u8) -> Option<u32> {
        self.header_send(address, false).await;
        let mut value = Some(0);
        for _ in 0..32 {
            let Some(bit) = self.bit_receive().await else {
                value = None;
                break;
            };
            value = value.map(|value| value << 1 | u32::from(bit));
        }
        self.stop_send().await;
        value
    }

    /// Halt the core.
    ///
    /// In a reset, such as the one at power-on, that is before its first
    /// instruction.
    pub async fn halt(&self) -> Result<(), Error> {
        self.write(DMCONTROL, HALTREQ | DMACTIVE).await;
        self.status_wait(HALTED).await?;
        self.write(DMCONTROL, DMACTIVE).await;
        Ok(())
    }

    /// Let the core run again. With dcsr.STEP set that is for one instruction.
    pub async fn resume(&self) -> Result<(), Error> {
        self.write(DMCONTROL, RESUMEREQ | DMACTIVE).await;
        self.status_wait(RESUMED).await
    }

    /// Whether the core is halted.
    pub async fn is_halted(&self) -> Result<bool, Error> {
        Ok(self.status(DMSTATUS).await? & HALTED == HALTED)
    }

    /// Reset the chip but for its debug module, and let it run.
    pub async fn reset(&self) -> Result<(), Error> {
        self.reset_with(0).await
    }

    /// Reset the chip but for its debug module, and halt the core before its
    /// first instruction.
    pub async fn reset_halted(&self) -> Result<(), Error> {
        self.reset_with(HALTREQ).await?;
        self.halt().await
    }

    /// Reset the chip, with `request` in dmcontrol throughout.
    async fn reset_with(&self, request: u32) -> Result<(), Error> {
        self.write(DMCONTROL, request | NDMRESET | DMACTIVE).await;
        self.status_wait(RESET).await?;
        self.write(DMCONTROL, request | DMACTIVE).await;
        self.write(DMCONTROL, request | ACKHAVERESET | DMACTIVE).await;
        Ok(())
    }

    /// Read the core's register `number`: see [`register`]. The core has to be
    /// halted.
    ///
    /// This and the methods below use data0, which firmware that prints through
    /// the debug module uses too.
    pub async fn register_read(&self, number: u16) -> Result<u32, Error> {
        self.command_run(REGISTER_READ | u32::from(number)).await?;
        self.read(DATA0).await.ok_or(Error::NoAnswer)
    }

    /// Write the core's register `number`, as [`Probe::register_read`] reads
    /// it.
    pub async fn register_write(&self, number: u16, value: u32) -> Result<(), Error> {
        self.write(DATA0, value).await;
        self.command_run(REGISTER_WRITE | u32::from(number)).await
    }

    /// Have the halted core run `program`, up to 8 words of instructions that
    /// end with an EBREAK if they are fewer.
    ///
    /// # Panics
    ///
    /// If it is longer.
    pub async fn program_run(&self, program: &[u32]) -> Result<(), Error> {
        assert!(program.len() <= 8, "the program buffer has 8 words");
        for (address, &word) in (PROGBUF0..).zip(program) {
            self.write(address, word).await;
        }
        self.command_run(PROGRAM_RUN).await
    }

    /// Have the halted core read the word at `address`.
    pub async fn word_read(&self, address: u32) -> Result<u32, Error> {
        // c.lw x9, 0(x8) and c.ebreak.
        self.word_access(address, None, 0x9002_4004).await
    }

    /// Have the halted core write `value` to the word at `address`.
    pub async fn word_write(&self, address: u32, value: u32) -> Result<(), Error> {
        // c.sw x9, 0(x8) and c.ebreak.
        self.word_access(address, Some(value), 0x9002_C004).await.map(drop)
    }

    /// Run `program` with `address` in x8 and `value` in x9. Returns what x9
    /// has then, and puts both registers back.
    async fn word_access(
        &self,
        address: u32,
        value: Option<u32>,
        program: u32,
    ) -> Result<u32, Error> {
        const X8: u16 = register::X0 + 8;
        const X9: u16 = register::X0 + 9;
        let old = (self.register_read(X8).await?, self.register_read(X9).await?);
        self.register_write(X8, address).await?;
        if let Some(value) = value {
            self.register_write(X9, value).await?;
        }
        let ran = self.program_run(&[program]).await;
        let value = self.register_read(X9).await?;
        self.register_write(X8, old.0).await?;
        self.register_write(X9, old.1).await?;
        ran.map(|()| value)
    }

    /// Run an abstract command to its end, and clear its error.
    async fn command_run(&self, command: u32) -> Result<(), Error> {
        self.write(COMMAND, command).await;
        let abstractcs = self.status_until(ABSTRACTCS, |abstractcs| abstractcs & BUSY == 0).await?;
        let error = (abstractcs & CMDERR) >> 8;
        if error != 0 {
            self.write(ABSTRACTCS, CMDERR).await;
            return Err(Error::Command(error as u8));
        }
        Ok(())
    }

    /// Wait until dmstatus has all of `bits`.
    async fn status_wait(&self, bits: u32) -> Result<(), Error> {
        self.status_until(DMSTATUS, |dmstatus| dmstatus & bits == bits).await.map(drop)
    }

    /// Read the register at `address` until it `is_done`.
    async fn status_until(&self, address: u8, is_done: impl Fn(u32) -> bool) -> Result<u32, Error> {
        let end = self.cx.now() + PATIENCE;
        loop {
            let status = self.status(address).await?;
            if is_done(status) {
                return Ok(status);
            }
            if self.cx.now() >= end {
                return Err(Error::TimedOut);
            }
        }
    }

    /// Read a register that never has all bits set, as the reserved ones of
    /// dmstatus and abstractcs are 0.
    async fn status(&self, address: u8) -> Result<u32, Error> {
        self.read(address).await.filter(|&status| status != u32::MAX).ok_or(Error::NoAnswer)
    }

    /// Send the start bit of a new packet, the address and whether it `writes`.
    async fn header_send(&self, address: u8, writes: bool) {
        assert!(address < 0x80, "an address on SWIO has 7 bits");
        self.bit_send(true).await;
        for bit in (0..7).rev() {
            self.bit_send(address >> bit & 1 != 0).await;
        }
        self.bit_send(writes).await;
    }

    async fn bit_send(&self, bit: bool) {
        self.cx.drive(self.driver, Drive::Low);
        self.cx.delay(if bit { LOW_1 } else { LOW_0 }).await;
        self.cx.drive(self.driver, Drive::High);
        self.cx.delay(HIGH).await;
    }

    /// Start a bit and see whether the chip holds the wire low. Returns `None`
    /// if that does not end.
    async fn bit_receive(&self) -> Option<bool> {
        let start = self.cx.now();
        self.cx.drive(self.driver, Drive::Low);
        self.cx.delay(LOW_1).await;
        self.cx.drive(self.driver, Drive::PullUp);
        self.cx.until(start + SAMPLE).await;
        let level = self.cx.level(self.swio);
        let finding = Finding::unclear_input(level, self.swio, self.cx.now(), "a debug probe");
        finding.into_iter().for_each(|finding| self.cx.report(finding));
        if level == Level::Low {
            self.cx.within(HELD, self.cx.changed(self.swio)).await?;
        }
        self.cx.delay(HIGH).await;
        Some(level != Level::Low)
    }

    /// Let go of the wire for a stop bit.
    async fn stop_send(&self) {
        self.cx.drive(self.driver, Drive::PullUp);
        self.cx.delay(STOP).await;
    }
}

/// A terminal for the text that firmware prints through the debug module, as
/// ch32fun's printf() does by default and its minichlink shows it.
///
/// The firmware has text in data0 while bit 7 is set. Bits 3:0 then are its
/// length, up to seven bytes, and 4. The text is in the other bytes of data0
/// and in data1, the low byte first. The terminal clears data0 once it has it.
///
/// It looks for text every millisecond. While the chip does not answer, as in
/// Standby mode, it tries to attach again as often.
pub struct Terminal {
    probe: Probe,
    attached: bool,
}

impl Terminal {
    /// Attach a probe with a terminal to the net of the chip's SWIO pin.
    pub fn new(sim: &mut Builder, swio: NetId) -> Terminal {
        Terminal { probe: Probe::new(sim, swio), attached: false }
    }

    /// The next bytes that the firmware prints, up to seven.
    ///
    /// Firmware built with ch32fun waits for its text to be taken, so call this
    /// again soon.
    pub async fn receive(&mut self) -> Vec<u8> {
        loop {
            if self.attached || self.probe.attach().await {
                let text = self.text_take().await;
                self.attached = text.is_some();
                if let Some(text) = text.filter(|text| !text.is_empty()) {
                    return text;
                }
            }
            self.probe.cx.delay(POLL).await;
        }
    }

    /// The text that the firmware has for the terminal, or `None` if the chip
    /// does not answer.
    async fn text_take(&self) -> Option<Vec<u8>> {
        // The firmware never has all bits set: bits 3:0 are 11 at most.
        let data0 = self.probe.read(DATA0).await.filter(|&data0| data0 != u32::MAX)?;
        if data0 & 0x80 == 0 {
            return Some(Vec::new());
        }
        let length = match data0 & 0xF {
            length @ 5..=11 => length as usize - 4,
            // The firmware only asks whether a debugger is there.
            _ => 0,
        };
        let mut text = data0.to_le_bytes()[1..].to_vec();
        if length > 3 {
            text.extend(self.probe.read(DATA1).await?.to_le_bytes());
        }
        text.truncate(length);
        // A chip that goes into Standby mode meanwhile leaves the rest of the
        // bits set, and still has the text when it wakes.
        if self.probe.read(DATA0).await != Some(data0) {
            return None;
        }
        self.probe.write(DATA0, 0).await;
        Some(text)
    }
}

#[cfg(test)]
mod tests;
