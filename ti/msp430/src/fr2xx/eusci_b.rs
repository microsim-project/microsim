//! The enhanced universal serial communication interface B, eUSCI_B, in SPI
//! mode. SLAU445I chapter 23, and SLASE59F section 6.10.8.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which hand the SPI mode to [`crate::spi`] with the
//! registers it uses. Their bits are where USCI_B's are: UCBxCTLW0's high byte
//! is UCBxCTL0 and its low byte UCBxCTL1.
//!
//! UCSSELx selects BRCLK for a master: 10b and 11b select SMCLK, SLASE59F
//! table 6-7, which the module counts in a clock domain of its own. A
//! character that the master shifts on SMCLK from the DCO before the FLL has
//! locked is a finding, as its time is not known: see [`crate::fr2xx::cs`].
//! In a low-power mode the master requests its clock while it is busy,
//! SLAU445I section 23.3.7, which SMCLKREQEN grants, section 3.2.12. A slave
//! needs no clock.
//!
//! UCSWRST holds the module in reset, set by a PUC, and a set of it clears
//! UCRXIE, UCTXIE, UCRXIFG, UCOE and UCFE and sets UCTXIFG, section 23.3.1.
//! UCBxIFG's flags request the module's one interrupt with their enables in
//! UCBxIE. UCBxIV gives the enabled flag first in priority, UCRXIFG 02h and
//! UCTXIFG 04h, and "Any access, read or write, of the UCxIV register
//! automatically resets the highest-pending interrupt flag", section
//! 23.3.8.3.
//!
//! The registers are words. Byte accesses reach UCBxCTLW0, UCBxBRW and
//! UCBxSTATW, which tables 23-11 and 24-3 name by their bytes too: a byte
//! access to another register faults.
//!
//! # Errata
//!
//! SLAZ664S USCI47: clearing UCSWRST of a slave with UCCKPH set while UCxCLK
//! is not at its idle level makes it send wrongly, and is undefined. USCI50:
//! writing UCxTXBUF while UCxSTE holds a 4-pin master inactive is too. USCI45,
//! the clock stretching of a master whose UCxCLK is asynchronous to MCLK, does
//! not arise, as SMCLK is the only BRCLK with a model.
//!
//! # Not modelled
//!
//! A fault: I2C mode, its registers among them, BRCLK from UCLK or MODCLK,
//! UCSSELx 00b and 01b, and UCSTEM, the slave enable that a 4-pin master
//! drives. What SLAU445I leaves unsettled faults too: a change of the
//! configuration while UCSWRST is clear, which section 23.3.1 says to make
//! with it set, a write to UCBxTXBUF in reset, and clearing UCSWRST after
//! UCRXIE, UCTXIE, UCRXIFG or UCTXIFG were written while it held them reset.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Peripheral as Description};

use super::cs::Line;
use super::sys::Shared;
use super::{read_lane, write_lane};
use crate::bcs::{self, Counting, Tick};
use crate::port::Pins;
use crate::spi::{Drivers, Family, Registers as SpiRegisters, Signals, Spi, ctl0, stat};
use crate::timer_a::Shared as _;

/// UCBxCTLW0's low byte's bits in SPI mode. SLAU445I section 23.5.1.
pub mod ctl1 {
    pub const UCSSEL: u8 = 0xC0;
    pub const UCSSEL_ACLK: u8 = 0x40;
    pub const UCSTEM: u8 = 0x02;
    pub const UCSWRST: u8 = 0x01;
}

/// UCBxSTATW's bits in SPI mode. SLAU445I section 23.5.3.
const STAT: u8 = stat::UCLISTEN | stat::UCFE | stat::UCOE;
/// UCRXIFG and UCTXIFG, and their enables. SLAU445I sections 23.5.6 and
/// 23.5.7.
const RX: u16 = 0x0001;
const TX: u16 = 0x0002;

/// What a change of the configuration while UCSWRST is clear faults with.
const CONFIGURING: PeripheralFault = PeripheralFault::Undefined {
    what: "a change of eUSCI_B's configuration while UCSWRST is clear, which SLAU445I section \
           23.3.1 says to make with it set",
};

/// What I2C mode faults with.
const I2C: PeripheralFault = PeripheralFault::Unmodelled { what: "eUSCI_B's I2C mode" };

/// What a finding of the module names as having noticed it.
const BY: &str = "eUSCI_B";

/// A register of eUSCI_B.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Ctlw0,
    Brw,
    Statw,
    Rxbuf,
    Txbuf,
    Ie,
    Ifg,
    Iv,
    /// One that only I2C mode has.
    I2c,
}

impl Register {
    /// The register that the description names `name`, of eUSCI_B `n`, such
    /// as UCB0CTLW0.
    fn named(n: &str, name: &str) -> Option<Register> {
        Some(match name.strip_prefix("UCB")?.strip_prefix(n)? {
            "CTLW0" => Register::Ctlw0,
            "BRW" => Register::Brw,
            "STATW" => Register::Statw,
            "RXBUF" => Register::Rxbuf,
            "TXBUF" => Register::Txbuf,
            "IE" => Register::Ie,
            "IFG" => Register::Ifg,
            "IV" => Register::Iv,
            "CTLW1" | "TBCNT" | "I2COA0" | "I2COA1" | "I2COA2" | "I2COA3" | "ADDRX" | "ADDMASK"
            | "I2CSA" => Register::I2c,
            _ => return None,
        })
    }

    /// Whether the tables name the register by its bytes too.
    fn bytes(self) -> bool {
        matches!(self, Register::Ctlw0 | Register::Brw | Register::Statw)
    }
}

#[derive(Clone, Debug)]
pub struct Regs {
    /// The module's name, like eUSCI_B0, as it uses a clock and its pins.
    name: String,
    /// Each register's address.
    registers: Vec<(u32, Register)>,
    /// The vector of its interrupt.
    vector: u32,
    /// UCBxCTL0, UCBxCTLW0's high byte.
    ctl0: u8,
    /// UCBxCTL1, UCBxCTLW0's low byte.
    ctl1: u8,
    /// UCBRx.
    brw: u16,
    /// UCBxSTATW, without UCBUSY.
    stat: u8,
    rxbuf: u8,
    txbuf: u8,
    ie: u8,
    ifg: u8,
    /// BRCLK, while UCSWRST is clear in master mode.
    clock: Option<Tick>,
    /// The low-power mode, SR's bits 7:4 shifted down, while the core
    /// sleeps.
    mode: u32,
    /// The module's clock domain.
    counting: Counting,
    spi: Spi,
}

pub type EusciB = Async<Regs>;

/// eUSCI_B `description` of `device`, which reads its inputs from the pins
/// in `pins` and drives its SPI outputs with `drivers`.
pub fn new(
    device: &Chip,
    description: &Description,
    pins: &Pins,
    drivers: Drivers,
) -> Result<EusciB, String> {
    let name = &description.name;
    let Some(n) = description.n.as_deref() else {
        return Err(format!("{name} has no number"));
    };
    let mut registers = Vec::new();
    for register in &description.registers {
        let Some(which) = Register::named(n, &register.name) else {
            return Err(format!("{name} has a register {} that eUSCI_B has not", register.name));
        };
        registers.push((register.address, which));
    }
    let vector = description.interrupts.iter().find(|i| i.name == "global");
    let Some(vector) = vector.map(|i| i.number) else {
        return Err(format!("{name} has no interrupt global"));
    };
    let regs = Regs {
        name: name.clone(),
        registers,
        vector,
        ctl0: ctl0::UCSYNC,
        ctl1: ctl1::UCSSEL | ctl1::UCSWRST,
        brw: 0,
        stat: 0,
        rxbuf: 0,
        txbuf: 0,
        ie: 0,
        ifg: TX as u8,
        clock: None,
        mode: 0,
        counting: Counting::default(),
        spi: Spi::new(Signals::of(device, name, pins), false),
    };
    Ok(Async::new(regs, move |cx| behaviour(cx, drivers)))
}

/// Keep the registers worked out and drive the outputs: again after a write,
/// after the core sleeps or wakes, after its clock changes, at the next thing
/// that happens, and at a change of an input.
async fn behaviour(cx: Cx<Regs>, drivers: Drivers) {
    let mut driven = None;
    loop {
        let (wake, outputs, inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            regs.counting.follow(regs.clock, bus);
            let (next, outputs, inputs) = regs.spi_view(|spi, spi_regs| {
                (spi.next(spi_regs, bus), spi.outputs(spi_regs), spi.watched(spi_regs))
            });
            (next.map(|time| bus.clock.edge_at_or_after(time)), outputs, inputs)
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

    /// Whether UCMODEx and UCSYNC select I2C mode.
    fn i2c_mode(&self) -> bool {
        self.ctl0 & ctl0::UCMODE == ctl0::UCMODE
    }

    /// SMCLK is stopped by the low-power mode `mode`.
    fn halted(cx: &BusCx, mode: u32) -> bool {
        cx.shared::<Shared>().stops(bcs::Line::Smclk, mode)
    }

    /// `f` with the SPI, the registers it uses, and `cx`.
    fn with_spi<T>(
        &mut self,
        cx: &mut BusCx,
        f: impl FnOnce(&mut Spi, &mut SpiRegisters, &mut BusCx) -> T,
    ) -> T {
        let halted = self.master() && Regs::halted(cx, self.mode);
        let mut regs = SpiRegisters {
            ctl0: self.ctl0,
            br: self.brw,
            stat: &mut self.stat,
            rxbuf: &mut self.rxbuf,
            txbuf: self.txbuf,
            flags: &mut self.ifg,
            family: Family::Eusci,
            halted,
        };
        f(&mut self.spi, &mut regs, cx)
    }

    /// `f` with the SPI and a copy of the registers it uses.
    fn spi_view<T>(&self, f: impl FnOnce(&Spi, &SpiRegisters) -> T) -> T {
        let (mut stat, mut rxbuf, mut ifg) = (self.stat, self.rxbuf, self.ifg);
        let regs = SpiRegisters {
            ctl0: self.ctl0,
            br: self.brw,
            stat: &mut stat,
            rxbuf: &mut rxbuf,
            txbuf: self.txbuf,
            flags: &mut ifg,
            family: Family::Eusci,
            halted: false,
        };
        f(&self.spi, &regs)
    }

    /// Work the module out up to `cx`'s time. A character under way on
    /// SMCLK whose frequency is not known is a finding.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Ok(());
        }
        self.with_spi(cx, Spi::catch_up::<Shared>)?;
        let counting = self.spi_view(Spi::needs_clock);
        if counting && !cx.shared::<Shared>().clocks.known_at(Line::Smclk, cx.time()) {
            cx.report(Finding::unknown_frequency(cx.time(), BY));
        }
        Ok(())
    }

    /// What UCBxIV reads: the enabled flag first in priority, as twice its
    /// bit's number and 2, or 0. SLAU445I section 23.5.8.
    fn iv(&self) -> u16 {
        match self.ifg & self.ie {
            0 => 0,
            pending => 2 * pending.trailing_zeros() as u16 + 2,
        }
    }

    /// Clear the enabled flag first in priority, as an access of UCBxIV
    /// does, and give what it read.
    fn take_iv(&mut self) -> u16 {
        let iv = self.iv();
        if iv != 0 {
            self.ifg &= !(1 << (iv / 2 - 1));
        }
        iv
    }

    // ---- configuration ----

    /// Hold the module in reset, as setting UCSWRST does. Section 23.3.1.
    fn hold(&mut self, cx: &mut BusCx) {
        self.clock = None;
        self.spi.stop();
        self.stat &= !(stat::UCOE | stat::UCFE);
        self.ie &= !(RX | TX) as u8;
        self.ifg = self.ifg & !RX as u8 | TX as u8;
        cx.shared_mut::<Shared>().clocks.count(&self.name, None);
    }

    /// Check what the registers set up, as UCSWRST is cleared.
    fn check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let both = (RX | TX) as u8;
        if self.ie & both != 0 || self.ifg & both != TX as u8 {
            return Err(PeripheralFault::Undefined {
                what: "clearing UCSWRST after eUSCI_B's UCRXIE, UCTXIE, UCRXIFG or UCTXIFG were \
                       written while it held them reset, which SLAU445I section 23.3.1 does not \
                       settle",
            });
        }
        if self.ctl0 & ctl0::UCSYNC == 0 {
            return Err(PeripheralFault::Undefined {
                what: "UCSYNC clear, which eUSCI_B has no asynchronous mode for",
            });
        }
        if self.i2c_mode() {
            return Err(I2C);
        }
        if self.master() {
            match self.ctl1 & ctl1::UCSSEL {
                0 => {
                    return Err(PeripheralFault::Undefined {
                        what: "an SPI master with UCSSELx = 00b, which SLAU445I table 23-12 \
                               reserves",
                    });
                }
                ctl1::UCSSEL_ACLK => {
                    return Err(PeripheralFault::Unmodelled {
                        what: "an SPI master counting MODCLK, UCSSELx 01b",
                    });
                }
                _ => {}
            }
            if self.ctl0 & ctl0::UCMODE != 0 && self.ctl1 & ctl1::UCSTEM != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "UCSTEM, the slave enable that a 4-pin SPI master drives on UCxSTE",
                });
            }
        } else if self.ctl0 & ctl0::UCCKPH != 0 {
            let idle = self.ctl0 & ctl0::UCCKPL != 0;
            if self.spi.clk(cx) != Some(idle) {
                return Err(PeripheralFault::Undefined {
                    what: "clearing UCSWRST of an SPI slave with UCCKPH set while UCxCLK is not \
                           at its idle level, after which SLAZ664S USCI47 says it sends wrongly",
                });
            }
        }
        self.spi_view(|_, regs| Spi::check(regs))
    }

    /// Release the module from reset, as clearing UCSWRST does, and have the
    /// clock system keep BRCLK, which a slave has not.
    fn release(&mut self, cx: &mut BusCx) {
        let master = self.master();
        let shared = cx.shared_mut::<Shared>();
        self.clock = master.then(|| shared.clocks.get(Line::Smclk));
        shared.clocks.count(&self.name, master.then_some(Line::Smclk));
        let clock = self.clock;
        self.with_spi(cx, |spi, regs, cx| spi.start(regs, clock, cx));
    }

    fn write_ctlw0(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (high, low) = ((value >> 8) as u8, value as u8);
        if high & ctl0::UCMODE == ctl0::UCMODE {
            return Err(I2C);
        }
        let low = low & (ctl1::UCSSEL | ctl1::UCSTEM | ctl1::UCSWRST);
        let releasing = !self.enabled() && low & ctl1::UCSWRST == 0;
        let staying = self.enabled() && low & ctl1::UCSWRST == 0;
        if staying && (high != self.ctl0 || low != self.ctl1) {
            return Err(CONFIGURING);
        }
        let old = (self.ctl0, self.ctl1);
        (self.ctl0, self.ctl1) = (high, low);
        if releasing {
            if let Err(fault) = self.check(cx) {
                (self.ctl0, self.ctl1) = old;
                return Err(fault);
            }
            self.release(cx);
        } else if old.1 & ctl1::UCSWRST == 0 && low & ctl1::UCSWRST != 0 {
            self.hold(cx);
        }
        Ok(())
    }

    fn write_statw(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.enabled() && (self.stat ^ value) & stat::UCLISTEN != 0 {
            return Err(CONFIGURING);
        }
        self.stat = value & STAT;
        Ok(())
    }

    /// A write to UCBxTXBUF. One that a 4-pin master's UCxSTE holds
    /// inactive is undefined, SLAZ664S USCI50.
    fn write_txbuf(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Err(PeripheralFault::Undefined {
                what: "a write to UCBxTXBUF while UCSWRST holds eUSCI_B in reset",
            });
        }
        if self.master() && self.spi.held() {
            return Err(PeripheralFault::Undefined {
                what: "a write to UCxTXBUF while UCxSTE holds a 4-pin SPI master inactive, \
                       whose character SLAZ664S USCI50 says may not go out correctly",
            });
        }
        if self.master() && Regs::halted(cx, self.mode) {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_B turning on SMCLK, which a low-power mode stops, to transmit",
            });
        }
        // "The MSB of UCxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.ctl0 & ctl0::UC7BIT != 0 { value & 0x7F } else { value };
        self.with_spi(cx, Spi::write_txbuf);
        Ok(())
    }

    /// The register at `addr`, if the access may be made.
    fn register(&self, addr: u32, size: Size) -> Result<(u32, Register), PeripheralFault> {
        let found = self.registers.iter().find(|&&(at, _)| at == addr & !1);
        let Some(&(at, register)) = found else {
            return Err(PeripheralFault::BadDataAddress { addr });
        };
        if register == Register::I2c {
            return Err(I2C);
        }
        if size != Size::Half && !register.bytes() {
            return Err(PeripheralFault::Undefined {
                what: "a byte access to a register of eUSCI_B that SLAU445I table 23-11 gives as \
                       a word",
            });
        }
        Ok((addr - at, register))
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (offset, register) = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = match register {
            Register::Ctlw0 => u16::from(self.ctl0) << 8 | u16::from(self.ctl1),
            Register::Brw => self.brw,
            Register::Statw => u16::from(self.stat | u8::from(self.spi.busy())),
            Register::Rxbuf if self.enabled() => u16::from(self.with_spi(cx, Spi::read_rxbuf)),
            Register::Rxbuf => u16::from(self.rxbuf),
            Register::Txbuf => u16::from(self.txbuf),
            Register::Ie => u16::from(self.ie),
            Register::Ifg => u16::from(self.ifg),
            Register::Iv => self.take_iv(),
            Register::I2c => unreachable!("I2C's registers fault"),
        };
        Ok(read_lane(value, offset, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (offset, register) = self.register(addr, size)?;
        self.catch_up(cx)?;
        let old = match register {
            Register::Ctlw0 => u16::from(self.ctl0) << 8 | u16::from(self.ctl1),
            Register::Brw => self.brw,
            Register::Statw => u16::from(self.stat),
            _ => 0,
        };
        let value = write_lane(old, offset, size, value);
        match register {
            Register::Ctlw0 => self.write_ctlw0(value, cx)?,
            Register::Brw if self.enabled() && value != self.brw => return Err(CONFIGURING),
            Register::Brw => self.brw = value,
            Register::Statw => self.write_statw(value as u8)?,
            Register::Rxbuf => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to UCBxRXBUF, which SLAU445I table 23-15 makes read-only",
                });
            }
            Register::Txbuf => self.write_txbuf(value as u8, cx)?,
            Register::Ie => self.ie = (value & (RX | TX)) as u8,
            Register::Ifg => self.ifg = (value & (RX | TX)) as u8,
            Register::Iv => _ = self.take_iv(),
            Register::I2c => unreachable!("I2C's registers fault"),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// UCBxIFG's flags request the interrupt with their enables.
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.ifg & self.ie != 0) << self.vector
    }

    /// The low-power mode may stop SMCLK, which a master requests while it
    /// is busy, unless SMCLKREQEN is clear.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let mode = mode.unwrap_or(0);
        if mode == self.mode {
            return Ok(false);
        }
        self.catch_up(cx)?;
        if self.spi_view(Spi::needs_clock) && Regs::halted(cx, mode) {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_B keeping SMCLK on, which a low-power mode stops with SMCLKREQEN \
                       clear, while it is busy",
            });
        }
        self.mode = mode;
        Ok(true)
    }
}
