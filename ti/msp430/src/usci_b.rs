//! USCI_B, such as the MSP430G2553's USCI_B0, in SPI mode, which
//! [`crate::spi`] models. SLAU144K chapters 16 and 17.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out what the module has done since
//! they last looked, at each access and when the function wakes for the
//! next thing that happens.
//!
//! UCSWRST holds the module in reset, set by a PUC, and a set of it clears
//! UCBxRXIE, UCBxTXIE, UCBxRXIFG, UCOE and UCFE and sets UCBxTXIFG
//! (section 16.3.1). The flags and enables are in IE2 and IFG2, which
//! request the interrupts (see [`crate::sfr`]). UCBxCTL0 resets to 01h,
//! UCSYNC set, as USCI_B has only synchronous modes (table 16-2).
//!
//! The registers are of an 8-bit peripheral module, which byte
//! instructions access, but UCBxI2COA and UCBxI2CSA, which are among the
//! 16-bit modules' and word instructions access (sections 17.4.8 and
//! 17.4.9). Another access faults.
//!
//! Not modelled, and a fault: I2C mode, UCMODEx = 3, and an SMCLK that SCG1
//! stops, which USCI would turn on again for the whole chip (section
//! 16.3.7). The basic clock module faults when BRCLK changes while UCSWRST
//! is clear.
//!
//! What SLAU144K leaves unsettled faults too: a change of the
//! configuration while UCSWRST is clear, which section 16.3.1 says to make
//! with it set, a write to UCBxTXBUF in reset, a clear of UCOE by software,
//! which "will not function correctly", and clearing UCSWRST after the
//! interrupt enables or flags were written while it held them reset.

use std::collections::BTreeMap;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::NetId;
use microsim_desc::{Chip, Peripheral as Description};

use crate::bcs::Line;
use crate::sfr::{IE2, IFG2, Shared};
use crate::spi::{Drivers, Registers as SpiRegisters, Signals, Spi, ctl0, stat};

/// UCBxCTL1's bits. SLAU144K sections 16.4.2 and 17.4.2.
pub mod ctl1 {
    pub const UCSSEL: u8 = 0xC0;
    pub const UCSSEL_ACLK: u8 = 0x40;
    pub const UCSWRST: u8 = 0x01;
}

/// UCB0RXIE and UCB0RXIFG in IE2 and IFG2. SLAU144K section 16.4.8.
const RX: u8 = 0x04;
/// UCB0TXIE and UCB0TXIFG in IE2 and IFG2.
const TX: u8 = 0x08;

/// What a change of the configuration while UCSWRST is clear faults with.
const CONFIGURING: PeripheralFault = PeripheralFault::Undefined {
    what: "a change of USCI's configuration while UCSWRST is clear, which SLAU144K section \
           16.3.1 says to make with it set",
};

/// A register of USCI_B.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Ctl0,
    Ctl1,
    Br0,
    Br1,
    I2cie,
    Stat,
    Rxbuf,
    Txbuf,
    I2coa,
    I2csa,
}

impl Register {
    /// The register that the description names `name`, of USCI_B `n`, such
    /// as UCB0CTL1.
    fn named(n: &str, name: &str) -> Option<Register> {
        Some(match name.strip_prefix("UCB")?.strip_prefix(n)? {
            "CTL0" => Register::Ctl0,
            "CTL1" => Register::Ctl1,
            "BR0" => Register::Br0,
            "BR1" => Register::Br1,
            "I2CIE" => Register::I2cie,
            "STAT" => Register::Stat,
            "RXBUF" => Register::Rxbuf,
            "TXBUF" => Register::Txbuf,
            "I2COA" => Register::I2coa,
            "I2CSA" => Register::I2csa,
            _ => return None,
        })
    }

    /// Whether the register is one of the 16-bit modules'.
    fn wide(self) -> bool {
        matches!(self, Register::I2coa | Register::I2csa)
    }
}

#[derive(Clone, Debug)]
pub struct Regs {
    /// The module's name, like USCI_B0, as it uses a clock and its pins.
    name: String,
    /// Each register's address.
    registers: Vec<(u32, Register)>,
    ctl0: u8,
    ctl1: u8,
    /// UCBxBR1 and UCBxBR0, UCBRx.
    br: u16,
    i2cie: u8,
    /// UCBxSTAT, without UCBUSY.
    stat: u8,
    rxbuf: u8,
    txbuf: u8,
    i2coa: u16,
    i2csa: u16,
    /// SCG1 is set: SMCLK is off.
    smclk_off: bool,
    spi: Spi,
}

pub type Usci = Async<Regs>;

/// USCI_B `description` of `device`, which reads its inputs from the pins
/// in `pins` and drives its SPI outputs with `drivers`.
pub fn new(
    device: &Chip,
    description: &Description,
    pins: &BTreeMap<String, NetId>,
    drivers: Drivers,
) -> Result<Usci, String> {
    let name = &description.name;
    if description.n.as_deref() != Some("0") {
        return Err(format!("{name}'s flags are not those of USCI_B0 in IE2 and IFG2"));
    }
    let mut registers = Vec::new();
    for register in &description.registers {
        let Some(which) = Register::named("0", &register.name) else {
            return Err(format!("{name} has a register {} that USCI_B has not", register.name));
        };
        registers.push((register.address, which));
    }
    let regs = Regs {
        name: name.clone(),
        registers,
        ctl0: ctl0::UCSYNC,
        ctl1: ctl1::UCSWRST,
        br: 0,
        i2cie: 0,
        stat: 0,
        rxbuf: 0,
        txbuf: 0,
        i2coa: 0,
        i2csa: 0,
        smclk_off: false,
        spi: Spi::new(Signals::of(device, name, pins), (RX, TX)),
    };
    Ok(Async::new(regs, move |cx| behaviour(cx, drivers)))
}

/// Keep the registers worked out and drive the outputs: again after a
/// write, after the core sleeps or wakes, after MCLK changes, at the next
/// thing that happens, and at a change of an input.
async fn behaviour(cx: Cx<Regs>, drivers: Drivers) {
    let mut driven = None;
    loop {
        let (wake, outputs, inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            regs.spi_view(|spi, spi_regs| {
                let wake = spi.next(spi_regs, bus).map(|time| bus.clock.edge_at_or_after(time));
                (wake, spi.outputs(spi_regs), spi.watched(spi_regs))
            })
        });
        drivers.drive(outputs, &mut driven, |driver, drive| cx.drive(driver, drive));
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let waits = waits.chain(wake.map(|cycle| cx.until(cycle)));
        first(waits.chain(inputs.into_iter().map(|net| cx.changed(net)))).await;
    }
}

impl Regs {
    fn enabled(&self) -> bool {
        self.ctl1 & ctl1::UCSWRST == 0
    }

    fn master(&self) -> bool {
        self.ctl0 & ctl0::UCMST != 0
    }

    /// The line that UCSSELx selects in master mode, if it is ACLK or
    /// SMCLK: in slave mode UCxCLK clocks the module.
    fn line(&self) -> Option<Line> {
        match self.ctl1 & ctl1::UCSSEL {
            _ if !self.master() => None,
            0 => None,
            ctl1::UCSSEL_ACLK => Some(Line::Aclk),
            _ => Some(Line::Smclk),
        }
    }

    /// BRCLK is SMCLK, which SCG1 stops.
    fn halted(&self) -> bool {
        self.smclk_off && self.line() == Some(Line::Smclk)
    }

    /// `f` with the SPI and the registers it uses.
    fn with_spi<T>(&mut self, f: impl FnOnce(&mut Spi, &mut SpiRegisters) -> T) -> T {
        let halted = self.halted();
        let mut regs = SpiRegisters {
            ctl0: self.ctl0,
            br: self.br,
            stat: &mut self.stat,
            rxbuf: &mut self.rxbuf,
            txbuf: self.txbuf,
            halted,
        };
        f(&mut self.spi, &mut regs)
    }

    /// `f` with the SPI and a copy of the registers it uses.
    fn spi_view<T>(&self, f: impl FnOnce(&Spi, &SpiRegisters) -> T) -> T {
        let (mut stat, mut rxbuf) = (self.stat, self.rxbuf);
        let regs = SpiRegisters {
            ctl0: self.ctl0,
            br: self.br,
            stat: &mut stat,
            rxbuf: &mut rxbuf,
            txbuf: self.txbuf,
            halted: self.halted(),
        };
        f(&self.spi, &regs)
    }

    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match self.enabled() {
            true => self.with_spi(|spi, regs| spi.catch_up(regs, cx)),
            false => Ok(()),
        }
    }

    /// Hold the module in reset, as setting UCSWRST does. Section 16.3.1.
    fn hold(&mut self, cx: &mut BusCx) {
        self.spi.stop();
        self.stat &= !(stat::UCOE | stat::UCFE);
        let shared = cx.shared_mut::<Shared>();
        shared.sfr[IE2] &= !(RX | TX);
        shared.sfr[IFG2] = shared.sfr[IFG2] & !RX | TX;
        shared.clocks.count(&self.name, None);
    }

    /// Check what the registers set up, as UCSWRST is cleared.
    fn check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if shared.sfr[IE2] & (RX | TX) != 0 || shared.sfr[IFG2] & (RX | TX) != TX {
            return Err(PeripheralFault::Undefined {
                what: "clearing UCSWRST after USCI's interrupt enables or flags were written \
                       while it held them reset, which SLAU144K section 16.3.1 does not settle",
            });
        }
        if self.ctl0 & ctl0::UCMODE == ctl0::UCMODE {
            return Err(PeripheralFault::Unmodelled { what: "USCI_B's I2C mode, UCMODEx = 3" });
        }
        if self.ctl0 & ctl0::UCSYNC == 0 {
            return Err(PeripheralFault::Undefined {
                what: "UCSYNC clear on USCI_B, which has only synchronous modes",
            });
        }
        let clock = self.line().and_then(|line| shared.clocks.get(line));
        if self.master() {
            if self.ctl1 & ctl1::UCSSEL == 0 {
                return Err(PeripheralFault::Undefined {
                    what: "an SPI master with UCSSELx = 0, which SLAU144K section 16.4.2 reserves",
                });
            }
            if clock.is_some_and(|clock| clock.phase > cx.time()) {
                return Err(PeripheralFault::Unmodelled {
                    what: "USCI counting a clock whose crystal is starting",
                });
            }
        }
        self.spi_view(|_, regs| Spi::check(regs, clock, cx))
    }

    /// Release the module from reset, as clearing UCSWRST does, and have the
    /// basic clock module keep BRCLK.
    fn release(&mut self, cx: &mut BusCx) {
        let line = self.line();
        let clock = line.and_then(|line| cx.shared::<Shared>().clocks.get(line));
        cx.shared_mut::<Shared>().clocks.count(&self.name, line);
        self.with_spi(|spi, regs| spi.start(regs, clock, cx));
    }

    /// The register at `addr`, if the access may be made.
    fn register(&self, addr: u32, size: Size) -> Result<Register, PeripheralFault> {
        let found = self.registers.iter().find(|&&(at, _)| at == addr);
        let register =
            found.map(|&(_, register)| register).ok_or(PeripheralFault::BadDataAddress { addr })?;
        if (size == Size::Byte) == register.wide() {
            return Err(PeripheralFault::Undefined {
                what: "a word access to USCI's byte registers, or a byte access to UCBxI2COA or \
                       UCBxI2CSA",
            });
        }
        Ok(register)
    }

    /// A write of `value` to a register that may only change in reset,
    /// which holds `old`.
    fn configure<T: PartialEq + Copy>(&self, old: T, value: T) -> Result<T, PeripheralFault> {
        match self.enabled() && value != old {
            true => Err(CONFIGURING),
            false => Ok(value),
        }
    }

    fn write_ctl1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let releasing = !self.enabled() && value & ctl1::UCSWRST == 0;
        if self.enabled() && value & ctl1::UCSWRST == 0 && (self.ctl1 ^ value) & !ctl1::UCSWRST != 0
        {
            return Err(CONFIGURING);
        }
        let old = std::mem::replace(&mut self.ctl1, value);
        if releasing {
            if let Err(fault) = self.check(cx) {
                self.ctl1 = old;
                return Err(fault);
            }
            self.release(cx);
        } else if old & ctl1::UCSWRST == 0 && value & ctl1::UCSWRST != 0 {
            self.hold(cx);
        }
        Ok(())
    }

    fn write_stat(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.enabled() && (self.stat ^ value) & stat::UCLISTEN != 0 {
            return Err(CONFIGURING);
        }
        if self.stat & !value & stat::UCOE != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a clear of UCOE by software, after which SLAU144K section 16.4.5 says it \
                       will not function correctly",
            });
        }
        self.stat = value & !stat::UCBUSY;
        Ok(())
    }

    fn write_txbuf(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Err(PeripheralFault::Undefined {
                what: "a write to UCBxTXBUF while UCSWRST holds USCI in reset",
            });
        }
        if self.halted() {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI turning on SMCLK, which SCG1 stops, to transmit",
            });
        }
        // "The MSB of UCxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.ctl0 & ctl0::UC7BIT != 0 { value & 0x7F } else { value };
        self.with_spi(|spi, regs| spi.write_txbuf(regs, cx));
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = match register {
            Register::Ctl0 => self.ctl0,
            Register::Ctl1 => self.ctl1,
            Register::Br0 => self.br as u8,
            Register::Br1 => (self.br >> 8) as u8,
            Register::I2cie => self.i2cie,
            Register::Stat => self.stat | u8::from(self.spi.busy()),
            Register::Rxbuf if self.enabled() => {
                self.with_spi(|spi, regs| spi.read_rxbuf(regs, cx))
            }
            Register::Rxbuf => self.rxbuf,
            Register::Txbuf => self.txbuf,
            Register::I2coa => return Ok(self.i2coa.into()),
            Register::I2csa => return Ok(self.i2csa.into()),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = self.register(addr, size)?;
        self.catch_up(cx)?;
        let (value, wide) = (value as u8, value as u16);
        match register {
            Register::Ctl0 => self.ctl0 = self.configure(self.ctl0, value)?,
            Register::Ctl1 => self.write_ctl1(value, cx)?,
            Register::Br0 => {
                let low = self.configure(self.br as u8, value)?;
                self.br = self.br & 0xFF00 | u16::from(low);
            }
            Register::Br1 => {
                let high = self.configure((self.br >> 8) as u8, value)?;
                self.br = self.br & 0x00FF | u16::from(high) << 8;
            }
            Register::I2cie => self.i2cie = self.configure(self.i2cie, value)?,
            Register::Stat => self.write_stat(value)?,
            Register::Rxbuf => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to UCBxRXBUF, which SLAU144K table 16-2 makes read-only",
                });
            }
            Register::Txbuf => self.write_txbuf(value, cx)?,
            Register::I2coa => self.i2coa = self.configure(self.i2coa, wide)?,
            Register::I2csa => self.i2csa = self.configure(self.i2csa, wide)?,
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// SCG1 is bit 3 of the mode, see [`crate::chip`]. It stops SMCLK,
    /// which USCI would turn on again while it is busy.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let smclk_off = mode.is_some_and(|mode| mode & 0b1000 != 0);
        if smclk_off == self.smclk_off {
            return Ok(false);
        }
        self.catch_up(cx)?;
        let busy = self.spi_view(Spi::needs_clock);
        if smclk_off && busy && self.line() == Some(Line::Smclk) {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI keeping SMCLK on, which SCG1 stops, while it is busy",
            });
        }
        self.smclk_off = smclk_off;
        Ok(true)
    }
}

#[cfg(test)]
mod tests;
