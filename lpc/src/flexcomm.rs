//! The Flexcomm interfaces: UM11126 rev 2.8 chapter 31.
//!
//! An interface is one of several serial peripherals, which the program selects
//! in PSELID. Of these the USART has a model, in [`crate::usart`]. An access to
//! another register before a function is selected is a fault, as is the
//! selection of one without a model. So is another function after a first, but
//! for a reset of the interface in between, as NXP's drivers have it: the
//! manual does not say what the registers hold then.
//!
//! The interface is in the domain of its function clock (see
//! [`crate::clocks`]). Its registers are on the clock of the bus, and work
//! without it. The interrupt request is the level of the status that the
//! registers show.
// TODO: turning the bus clock of an interface off, in AHBCLKCTRL, does not stop
// what is on its lines here. The manual does not say what it does.

use std::pin::Pin;

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::net::Drive;
use microsim_core::sim::{first, join};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::pads::{LINES, Line};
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

#[derive(Clone)]
pub(crate) struct Flexcomm {
    /// The number of the interface.
    number: usize,
    /// Its interrupt.
    irq: u32,
    lines: [Line; LINES.len()],
    /// The bits of PSELID that say which functions it has.
    present: u32,
    /// PERSEL and LOCK of PSELID.
    select: u32,
    pub usart: Usart,
}

impl Flexcomm {
    /// The interface `number`, which has `functions` on `lines` and requests
    /// the interrupt `irq`.
    pub fn new(number: usize, irq: u32, functions: &[u32], lines: [Line; LINES.len()]) -> Flexcomm {
        let bits = functions.iter().map(|function| 1 << (PRESENT_AT + function - 1));
        let usart = Usart::new(number, lines);
        Flexcomm { number, irq, lines, present: bits.sum(), select: 0, usart }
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
            0 | USART => None,
            SPI => Some("the SPI function of a Flexcomm interface"),
            I2C => Some("the I2C function of a Flexcomm interface"),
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
        if selects {
            self.usart.start(cx);
        }
        Ok(())
    }

    /// Return to the state after reset, and leave the lines alone. What runs
    /// over time starts anew.
    fn clear(&mut self, cx: &mut BusCx) {
        for line in &self.lines {
            cx.drive(line.out.1, Drive::HighZ);
        }
        self.select = 0;
        self.usart = Usart::new(self.number, self.lines);
    }
}

/// Whether the interface `number` has a function clock.
pub(crate) fn is_clocked(number: usize, cx: &BusCx) -> bool {
    let now = cx.time();
    let clock = cx.shared::<Shared>().clocks.flexcomm(number, now);
    clock.is_some_and(|(_, from)| from <= now)
}

/// Do what the selected function does over time, for as long as the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Flexcomm>>) {
    join(clock_watch(&cx), functions(&cx)).await;
}

/// Run the function while it is enabled, and from anew once it is enabled
/// again.
async fn functions(cx: &Cx<Bus<Flexcomm>>) {
    type Task<'a> = Pin<Box<dyn Future<Output = ()> + Send + 'a>>;
    loop {
        let (epoch, runs) = cx.regs(|bus| (bus.block.usart.epoch, bus.block.usart.is_enabled()));
        let over = async {
            while cx.regs(|bus| bus.block.usart.epoch) == epoch {
                cx.written().await;
            }
        };
        if runs {
            let tasks: [Task; 2] = [Box::pin(usart::run(cx)), Box::pin(over)];
            first(tasks).await;
        } else {
            over.await;
        }
    }
}

/// Report each change of the function clock, and each stop, while there is a
/// character on the line.
async fn clock_watch(cx: &Cx<Bus<Flexcomm>>) {
    let mut last = None;
    loop {
        cx.access(|bus, cx| {
            let now = cx.time();
            let clock = cx.shared::<Shared>().clocks.flexcomm(bus.block.number, now);
            let hz = clock.map(|(rate, _)| rate.hz);
            if let Some(by) = bus.block.usart.at_work()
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
        match (offset, self.function()) {
            (PSELID, _) => Ok(ID | self.present | self.select),
            // "This register is read-only and will read as 0 until a specific
            // Flexcomm Interface function is selected".
            (PID, 0) => Ok(0),
            (PID, _) => Ok(usart::ID),
            (_, 0) => Err(NOT_SELECTED),
            _ => self.usart.read(offset, cx),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match (offset, self.function()) {
            (PSELID, _) => self.select(value, cx),
            (PID, _) => Err(Refused::Unmodelled("a write to a register that is only read")),
            (_, 0) => Err(NOT_SELECTED),
            _ => self.usart.write(offset, value, cx),
        }
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        self.clear(cx);
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.clear(cx);
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        if self.usart.is_requesting() { 1 << self.irq } else { 0 }
    }
}

const NOT_SELECTED: Refused =
    Refused::Unmodelled("a Flexcomm interface without a function selected in PSELID");
