//! The serial interfaces that share an ID and its registers: SPI, SPIM, SPIS,
//! TWI, TWIM and TWIS.
//!
//! 4413_417 v1.11 section 4.2.4 has which there are at each address, and
//! ENABLE says which of them it is. "Disabling a peripheral that has the same
//! ID as the SPI will not reset any of the registers that are shared with the
//! SPI" (section 6.24.1.2), so that they are here, and what each of the
//! interfaces does is in a module of its own.
//!
//! What a register's value means depends on the interface, so that the values
//! are only checked once they are used.
//!
//! # What is a fault
//!
//! What the document does not define or allow: a task while the interface is
//! not enabled, changing the pins while it is, and disabling it or changing how
//! it sends before a transfer has ended.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::join;
use microsim_core::sim::net::{InputId, NetId};

use crate::easydma::{Channel, RXD as RXD_DMA, TXD as TXD_DMA};
use crate::interface::{self, Block, Io, Model, Refused, Short};
use crate::nvmc::Area;
use crate::pads::{Pin, Use, pin_release, pin_take};
use crate::spi::Spi;
use crate::spim::Spim;
use crate::spis::Spis;
use crate::twi::Twi;
use crate::twi_bus::{SCL, SDA};
use crate::twis::Twis;
use crate::{Shared, spi, spim, spis, twi, twis};

const ERRORSRC: u32 = 0x4C4;
const ENABLE: u32 = 0x500;
const PSEL: u32 = 0x508;
const PSEL_END: u32 = PSEL + 4 * 4;
const RXD: u32 = 0x518;
const TXD: u32 = 0x51C;
const FREQUENCY: u32 = 0x524;
const CONFIG: u32 = 0x554;
const ADDRESS: u32 = 0x588;
const ORC: u32 = 0x5C0;

/// CONNECT of the PSEL registers: disconnected.
const DISCONNECTED: u32 = 1 << 31;

/// The interfaces, with the values that ENABLE has for them.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Mode {
    Off = 0,
    Spi = 1,
    Spis = 2,
    Twi = 5,
    Twim = 6,
    Spim = 7,
    Twis = 9,
}

/// The shortcuts of all of them, which have bits of their own.
const SHORTS: [Short; 12] = {
    let [a, b, c, d, e, f, g, h] = twi::SHORTS;
    let [i, j] = twis::SHORTS;
    [a, b, c, d, e, f, g, h, i, j, spim::END_START, spis::END_ACQUIRE]
};

#[derive(Clone)]
pub(crate) struct Serial {
    pub ram: Area,
    /// The kinds of the interfaces that there are.
    kinds: Vec<String>,
    pub mode: Mode,
    /// The registers that they share.
    pub psel: [u32; 4],
    pub frequency: u32,
    pub config: u32,
    pub address: u32,
    pub orc: u8,
    pub rxd: Channel,
    pub txd: Channel,
    pub spi: Spi,
    pub spim: Spim,
    pub twi: Twi,
    pub spis: Spis,
    pub twis: Twis,
}

impl Serial {
    /// Interfaces of `kinds`, with buffers in `ram`. SPIM3 is the only one
    /// `alone` at its address.
    pub fn new(ram: Area, kinds: &[&str]) -> Serial {
        let alone = kinds == ["spim"];
        Serial {
            ram,
            kinds: kinds.iter().map(|&kind| kind.into()).collect(),
            mode: Mode::Off,
            psel: [u32::MAX; 4],
            frequency: 0x0400_0000,
            config: 0,
            address: 0,
            orc: 0,
            rxd: Channel::with_list(),
            txd: Channel::with_list(),
            spi: Spi::default(),
            spim: Spim::new(alone),
            twi: Twi::default(),
            spis: Spis::new(),
            twis: Twis::new(),
        }
    }

    fn has(&self, kind: &str) -> bool {
        self.kinds.iter().any(|other| other == kind)
    }

    /// The number of the pin that the value `psel` of a PSEL register selects,
    /// if it does.
    pub fn pin_of(psel: u32) -> Option<usize> {
        (psel & DISCONNECTED == 0).then_some(psel as usize & 0x3F)
    }

    /// The number of the pin of `signal`, if it has one.
    pub fn pin(&self, signal: usize) -> Option<usize> {
        Serial::pin_of(self.psel[signal])
    }

    /// The net and the input of `signal`, if its pin is on the package.
    pub fn input(&self, signal: usize, bus: &BusCx) -> Option<(NetId, InputId)> {
        bus.shared::<Shared>().pads.pin(self.pin(signal)?)?.input()
    }

    /// Whether `signal` has a pin with its input buffer connected.
    pub fn is_input_connected(&self, signal: usize, bus: &BusCx) -> bool {
        let pin = self.pin(signal).and_then(|pin| bus.shared::<Shared>().pads.pin(pin));
        pin.is_some_and(Pin::is_connected)
    }

    /// The pins that it has while it is enabled.
    fn pins(&self) -> Vec<(usize, Use)> {
        match self.mode {
            Mode::Off => Vec::new(),
            Mode::Spi | Mode::Spim => self.spi_pins(),
            Mode::Spis => self.spis_pins(),
            Mode::Twi | Mode::Twim | Mode::Twis => {
                let pins = [SCL, SDA].into_iter().filter_map(|signal| self.pin(signal));
                pins.map(|pin| (pin, Use::Output(true))).collect()
            }
        }
    }

    /// Whether a transfer has yet to end, or to stop.
    fn is_busy(&self) -> bool {
        match self.mode {
            Mode::Off => false,
            Mode::Spi => self.spi.is_busy(),
            Mode::Spim => self.spim.is_busy(),
            Mode::Twi | Mode::Twim => self.twi.is_busy(),
            Mode::Spis => self.spis.is_busy(),
            Mode::Twis => self.twis.is_busy(),
        }
    }

    fn enable(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let mode = match value {
            0 => Mode::Off,
            1 if self.has("spi") => Mode::Spi,
            2 if self.has("spis") => Mode::Spis,
            5 if self.has("twi") => Mode::Twi,
            6 if self.has("twim") => Mode::Twim,
            7 if self.has("spim") => Mode::Spim,
            9 if self.has("twis") => Mode::Twis,
            _ => return Err(Refused::Undefined("a reserved value of ENABLE")),
        };
        if mode == self.mode {
            return Ok(());
        }
        if self.is_busy() {
            return Err(Refused::Undefined(
                "disabling a serial interface before its transfer has ended",
            ));
        }
        if self.mode != Mode::Off && mode != Mode::Off {
            return Err(Refused::Undefined(
                "a serial interface that becomes another while enabled",
            ));
        }
        self.pins().into_iter().for_each(|(pin, uses)| pin_release(bus, pin, uses));
        self.spi = Spi::default();
        self.twi.idle();
        self.spis.idle();
        self.twis.idle();
        match mode {
            Mode::Twi | Mode::Twim | Mode::Twis => self.twi_check(bus)?,
            Mode::Spis => self.spis_check(bus)?,
            Mode::Off | Mode::Spi | Mode::Spim => {}
        }
        self.mode = mode;
        for (pin, uses) in self.pins() {
            pin_take(bus, pin, uses)?;
        }
        Ok(())
    }

    /// Refuse to change how it sends while it does.
    pub fn idle_check(&self) -> Result<(), Refused> {
        if self.is_busy() {
            return Err(Refused::Undefined("a change of how a serial interface sends as it does"));
        }
        Ok(())
    }
}

impl Model for Serial {
    const SHORTS: &'static [Short] = &SHORTS;

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match self.mode {
            Mode::Off => {
                Err(Refused::Undefined("a task of a serial interface that is not enabled"))
            }
            Mode::Spi => Err(Refused::Undefined("a task of another interface than the SPI")),
            Mode::Spim => self.spim_task(task, io),
            Mode::Twi | Mode::Twim => self.twi_task(task, io),
            Mode::Spis => self.spis.task(task, io),
            Mode::Twis => self.twis.task(task, io),
        }
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            ENABLE => self.mode as u32,
            PSEL..PSEL_END => self.psel[(offset - PSEL) as usize / 4],
            ERRORSRC if self.has("twim") => self.twi.errorsrc,
            RXD if self.mode == Mode::Spi => self.spi.read(io)?,
            RXD if self.mode == Mode::Twi => self.twi.read(io)?,
            TXD if self.has("spi") => self.spi.txd.into(),
            FREQUENCY => self.frequency,
            RXD_DMA..TXD_DMA => self.rxd.read(offset - RXD_DMA)?,
            TXD_DMA..CONFIG => self.txd.read(offset - TXD_DMA)?,
            CONFIG => self.config,
            ADDRESS if self.has("twim") => self.address,
            ORC => self.orc.into(),
            _ => {
                let mut read = self.spim.read(offset);
                if self.has("spis") {
                    read = read.or_else(|_| self.spis.read(offset));
                }
                if self.has("twis") {
                    read = read.or_else(|_| self.twis.read(offset));
                }
                read?
            }
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match offset {
            ENABLE => self.enable(value, io.bus)?,
            // They "must only be configured when the SPI master is disabled."
            PSEL..PSEL_END if self.mode != Mode::Off => {
                return Err(Refused::Undefined(
                    "a write of a PSEL register of an enabled serial interface",
                ));
            }
            PSEL..PSEL_END => self.psel[(offset - PSEL) as usize / 4] = value,
            ERRORSRC if self.has("twim") => self.twi.errorsrc &= !value,
            TXD if self.mode == Mode::Spi => self.spi_write(value as u8, io)?,
            TXD if self.mode == Mode::Twi => self.twi.write(value as u8)?,
            FREQUENCY => {
                self.idle_check()?;
                self.frequency = value;
            }
            RXD_DMA..TXD_DMA => self.rxd.write(offset - RXD_DMA, value)?,
            TXD_DMA..CONFIG => self.txd.write(offset - TXD_DMA, value)?,
            CONFIG => {
                self.idle_check()?;
                self.config = value;
                self.spi_idle(io.bus);
            }
            // "PSEL.SCL, PSEL.SDA, CONFIG, and the ADDRESS[n] registers must be
            // configured prior to enabling the TWI slave".
            ADDRESS..ORC if self.mode == Mode::Twis => {
                return Err(Refused::Undefined("a change of how an enabled TWIS answers"));
            }
            ADDRESS if self.has("twim") => {
                self.idle_check()?;
                self.address = value;
            }
            ORC => self.orc = value as u8,
            _ if self.spim.is_full => self.spim_write(offset, value, io.bus)?,
            _ if Serial::spim_ignores(offset) => {}
            _ if self.has("twis") && Twis::has(offset) => self.twis.write(offset, value)?,
            _ => self.spis.write(offset, value, self.mode == Mode::Off)?,
        }
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        !matches!(self.mode, Mode::Spi | Mode::Twi) && self.is_busy()
    }

    /// The GPIO takes its pins back by itself.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

/// Send and receive.
pub(crate) async fn run(cx: Cx<Block<Serial>>) {
    join(transfer(&cx), interface::run(cx)).await;
}

async fn transfer(cx: &Cx<Block<Serial>>) {
    loop {
        match cx.regs(|block| block.model.mode) {
            Mode::Off => cx.written().await,
            Mode::Spi => spi::step(cx).await,
            Mode::Spim => spim::step(cx).await,
            Mode::Twi | Mode::Twim => twi::step(cx).await,
            Mode::Spis => spis::step(cx).await,
            Mode::Twis => twis::step(cx).await,
        }
    }
}

/// Do something that can generate events.
pub(crate) fn act(
    cx: &Cx<Block<Serial>>,
    act: impl FnOnce(&mut Serial, &mut Io) -> Result<(), Refused>,
) {
    cx.access(|block, bus| block.drive(bus, act));
}
