//! The Flexcomm interfaces: UM11126 rev 2.8 chapter 31.
//!
//! An interface is one of several serial peripherals, which the program selects
//! in PSELID. Of these the USART has a model, in [`crate::usart`], the SPI, in
//! [`crate::spi`], and the I2C, in [`crate::i2c`]. An access to another
//! register before a function is selected is a fault, as is the selection of
//! one without a model. So is another function after a first, but for a reset
//! of the interface in between, as NXP's drivers have it: the manual does not
//! say what the registers hold then.
//!
//! The interface is in the domain of its function clock (see
//! [`crate::clocks`]), which ticks twice in a period of it for the SPI. Its
//! registers are on the clock of the bus, and work without it. The interrupt
//! request is the level of the status that the registers show. So are the two
//! requests to the DMAs, one to receive, or of an I2C slave, and one to
//! transmit, or of an I2C master.
// TODO: turning the bus clock of an interface off, in AHBCLKCTRL, does not stop
// what is on its lines here. The manual does not say what it does.

use std::future::poll_fn;
use std::pin::{Pin, pin};

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Size};
use microsim_core::sim::net::Drive;
use microsim_core::sim::{first, join};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::clocks::{self, Function};
use crate::i2c::{self, I2c};
use crate::pads::{LINES, Line};
use crate::signals::{Request, Signals, Wire};
use crate::spi::{self, Spi};
use crate::usart::{self, Usart};

const PSELID: u32 = 0xFF8;
const PID: u32 = 0xFFC;

/// The registers that all interfaces have (table 598).
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "PSELID", offset: PSELID, reset: Some(ID) },
    Modelled { name: "PID", offset: PID, reset: Some(0) },
];

/// PSELID (table 599): PERSEL, LOCK, the bits from 4 on that say which
/// functions there are, and ID.
const PERSEL: u32 = 7;
const LOCK: u32 = 1 << 3;
const PRESENT_AT: u32 = 4;
const ID: u32 = 0x00102 << 12;

/// The functions, by their numbers in PERSEL. That of the I2S to receive is one
/// more than the one to transmit.
pub(crate) const USART: u32 = 1;
const SPI: u32 = 2;
const I2C: u32 = 3;
const I2S: u32 = 4;
const I2S_RECEIVE: u32 = 5;

/// The names of the functions' peripherals, without the number of the
/// interface.
pub(crate) const FUNCTIONS: [(&str, u32); 4] =
    [("USART", USART), ("SPI", SPI), ("I2C", I2C), ("I2S", I2S)];

/// The registers that the models of the functions have.
pub(crate) const REGISTERS_OF: [(&str, u32, &[&[Modelled]]); 3] = [
    ("USART", USART, &[usart::REGISTERS, usart::FIFO_REGISTERS]),
    ("SPI", SPI, &[spi::REGISTERS, spi::FIFO_REGISTERS]),
    ("I2C", I2C, &[i2c::REGISTERS]),
];

#[derive(Clone)]
pub(crate) struct Flexcomm {
    /// The number of the interface.
    number: usize,
    /// Its interrupt.
    irq: u32,
    lines: [Line; LINES.len()],
    /// The nets of its requests to the DMAs, to receive and to transmit, and
    /// whether they are high.
    wires: [Wire; 2],
    requested: [bool; 2],
    /// The bits of PSELID that say which functions it has.
    present: u32,
    /// PERSEL and LOCK of PSELID.
    select: u32,
    pub usart: Usart,
    pub spi: Spi,
    pub i2c: I2c,
}

impl Flexcomm {
    /// The interface `number`, which has `functions` on `lines`, requests the
    /// interrupt `irq`, and the DMA by `signals`.
    pub fn new(
        number: usize,
        irq: u32,
        functions: &[u32],
        lines: [Line; LINES.len()],
        signals: &Signals,
    ) -> Flexcomm {
        let bits = functions.iter().map(|function| 1 << (PRESENT_AT + function - 1));
        Flexcomm {
            number,
            irq,
            lines,
            wires: [Request::Receive(number), Request::Transmit(number)]
                .map(|request| signals.request(request)),
            requested: [false; 2],
            present: bits.sum(),
            select: 0,
            usart: Usart::new(number, lines),
            spi: Spi::new(number, lines),
            i2c: I2c::new(number, lines),
        }
    }

    fn function(&self) -> u32 {
        self.select & PERSEL
    }

    /// Have PSELID be `value`, of which the rest only reads.
    fn select(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        // "Peripheral select is locked and cannot be changed until this
        // Flexcomm Interface or the entire device is reset."
        if self.select & LOCK != 0 {
            return Ok(());
        }
        let function = value & PERSEL;
        let unmodelled = match function {
            0 | USART | SPI | I2C => None,
            I2S | I2S_RECEIVE => Some("the I2S function of a Flexcomm interface"),
            _ => Some("a reserved PERSEL of PSELID"),
        };
        if let Some(what) = unmodelled {
            return Err(Refused::Unmodelled(what));
        }
        if function != 0 && self.present & 1 << (PRESENT_AT + function - 1) == 0 {
            return Err(Refused::Unmodelled("a function that the Flexcomm interface lacks"));
        }
        if self.function() != 0 && function != self.function() {
            return Err(Refused::Unmodelled(
                "another function of a Flexcomm interface without a reset of it",
            ));
        }
        let selects = self.function() == 0 && function != 0;
        self.select = value & (PERSEL | LOCK);
        match function {
            USART if selects => self.usart.start(cx),
            SPI if selects => self.clock_double(true, cx),
            _ => {}
        }
        Ok(())
    }

    /// Return to the state after reset, and leave the lines alone. What runs
    /// over time starts anew.
    fn clear(&mut self, cx: &mut BusCx) {
        for line in &self.lines {
            cx.drive(line.out.1, Drive::HighZ);
        }
        if self.function() == SPI {
            self.clock_double(false, cx);
        }
        self.select = 0;
        self.usart = Usart::new(self.number, self.lines);
        self.spi = Spi::new(self.number, self.lines);
        self.i2c = I2c::new(self.number, self.lines);
    }

    /// Drive the requests to the DMAs as the selected function has them.
    fn requests_drive(&mut self, cx: &mut BusCx) {
        let (receives, transmits) = match self.function() {
            0 => (false, false),
            SPI => self.spi.dma_requests(),
            I2C => self.i2c.dma_requests(),
            _ => self.usart.dma_requests(),
        };
        let requested = [receives, transmits];
        let before = std::mem::replace(&mut self.requested, requested);
        for ((wire, requested), before) in self.wires.iter().zip(requested).zip(before) {
            if requested != before {
                wire.drive(requested, cx);
            }
        }
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match (offset, self.function()) {
            (PSELID, _) => Ok(ID | self.present | self.select),
            // "This register is read-only and will read as 0 until a specific
            // Flexcomm Interface function is selected".
            (PID, 0) => Ok(0),
            (PID, SPI) => Ok(spi::ID),
            (PID, I2C) => Ok(i2c::ID),
            (PID, _) => Ok(usart::ID),
            (_, 0) => Err(NOT_SELECTED),
            (_, SPI) => self.spi.read(offset, cx),
            (_, I2C) => self.i2c.read(offset, cx),
            _ => self.usart.read(offset, cx),
        }
    }

    fn register_write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match (offset, self.function()) {
            (PSELID, _) => self.select(value, cx),
            (PID, _) => Err(Refused::Unmodelled("a write to a register that is only read")),
            (_, 0) => Err(NOT_SELECTED),
            (_, SPI) => self.spi.write(offset, value, cx),
            (_, I2C) => self.i2c.write(offset, value, cx),
            _ => self.usart.write(offset, value, cx),
        }
    }

    /// Have the interface's domain tick twice in a period of its function
    /// clock, or not.
    fn clock_double(&self, on: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        shared.doubled[self.number] = on;
        let clocks = shared.clocks;
        clocks.function_run(Function::Flexcomm(self.number), cx);
    }

    /// The selected function, and a number that changes as it is turned on or
    /// off.
    fn epoch(&self) -> (u32, u64) {
        match self.function() {
            SPI => (SPI, self.spi.epoch),
            // It follows the bus also while it is off.
            I2C => (I2C, 0),
            function => (function, self.usart.epoch),
        }
    }

    /// The selected function's name, if it is using its clock.
    fn at_work(&self) -> Option<&'static str> {
        match self.function() {
            SPI => self.spi.at_work(),
            I2C => self.i2c.at_work(),
            _ => self.usart.at_work(),
        }
    }
}

/// Whether the interface `number` has a function clock.
pub(crate) fn is_clocked(number: usize, cx: &BusCx) -> bool {
    clocks::is_clocked(Function::Flexcomm(number), cx)
}

/// Do what the selected function does over time, for as long as the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Flexcomm>>) {
    // The requests to the DMAs follow whatever the function does.
    let mut work = pin!(join(clock_watch(&cx), functions(&cx)));
    poll_fn(|context| {
        let done = work.as_mut().poll(context);
        cx.access(|bus, cx| bus.block.requests_drive(cx));
        done
    })
    .await;
}

/// Run the function while it is enabled, and from anew once it is enabled
/// again.
async fn functions(cx: &Cx<Bus<Flexcomm>>) {
    type Task<'a> = Pin<Box<dyn Future<Output = ()> + Send + 'a>>;
    loop {
        let (epoch, usart_runs, spi_runs) = cx.regs(|bus| {
            let block = &bus.block;
            (block.epoch(), block.usart.is_enabled(), block.spi.is_enabled())
        });
        let over = async {
            while cx.regs(|bus| bus.block.epoch()) == epoch {
                cx.written().await;
            }
        };
        let task: Task = match epoch.0 {
            USART if usart_runs => Box::pin(usart::run(cx)),
            SPI if spi_runs => Box::pin(spi::run(cx)),
            I2C => Box::pin(i2c::run(cx)),
            _ => {
                over.await;
                continue;
            }
        };
        first([task, Box::pin(over)]).await;
    }
}

/// Report each change of the function clock, and each stop, while there is a
/// character on the line.
async fn clock_watch(cx: &Cx<Bus<Flexcomm>>) {
    let mut last = None;
    loop {
        cx.access(|bus, cx| {
            let now = cx.time();
            let clock =
                cx.shared::<Shared>().clocks.function(Function::Flexcomm(bus.block.number), now);
            let hz = clock.map(|(rate, _)| rate.hz);
            if let Some(by) = bus.block.at_work()
                && last.is_some()
                && hz != last
            {
                cx.report(match hz {
                    Some(_) => Finding::clock_changed(now, by),
                    None => Finding::clock_stopped(now, by),
                });
            }
            last = hz;
        });
        cx.clock_changed().await;
    }
}

impl Block for Flexcomm {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let value = self.register_read(offset, cx);
        self.requests_drive(cx);
        value
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.register_write(offset, value, cx)?;
        self.requests_drive(cx);
        Ok(())
    }

    fn narrow_read(&mut self, offset: u32, size: Size, cx: &mut BusCx) -> Result<u32, Refused> {
        let value = match self.function() {
            0 => Err(NOT_SELECTED),
            SPI => self.spi.narrow_read(offset, size, cx),
            I2C => self.i2c.narrow_read(offset, cx),
            _ => self.usart.narrow_read(offset, size, cx),
        };
        self.requests_drive(cx);
        value
    }

    fn narrow_write(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        match self.function() {
            0 => Err(NOT_SELECTED),
            SPI => self.spi.narrow_write(offset, size, value, cx),
            I2C => self.i2c.narrow_write(offset, value, cx),
            _ => self.usart.narrow_write(offset, value, cx),
        }?;
        self.requests_drive(cx);
        Ok(())
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        self.clear(cx);
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.clear(cx);
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        let requests = match self.function() {
            SPI => self.spi.is_requesting(),
            I2C => self.i2c.is_requesting(),
            _ => self.usart.is_requesting(),
        };
        if requests { 1 << self.irq } else { 0 }
    }
}

const NOT_SELECTED: Refused =
    Refused::Unmodelled("a Flexcomm interface without a function selected in PSELID");
