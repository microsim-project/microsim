//! USCI_B, such as the MSP430G2553's USCI_B0, in SPI mode, which
//! [`crate::spi`] models, and in I2C mode, UCMODEx = 3, which [`crate::i2c`]
//! models. SLAU144K chapters 16 and 17.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out what the module has done since
//! they last looked, at each access and when the function wakes for the
//! next thing that happens.
//!
//! UCSWRST holds the module in reset, set by a PUC. In SPI mode a set of it
//! clears UCBxRXIE, UCBxTXIE, UCBxRXIFG, UCOE and UCFE and sets UCBxTXIFG
//! (section 16.3.1), and in I2C mode it lets the bus go and clears bits 6
//! to 0 of UCBxSTAT, UCBxRXIE, UCBxTXIE and UCBxRXIFG (section 17.3.1).
//! Selecting I2C mode in reset sets UCBxTXIFG (section 17.3.7.1). The flags
//! and enables are in IE2 and IFG2, which request the interrupts (see
//! [`crate::sfr`]). UCBxCTL0 resets to 01h, UCSYNC set, as USCI_B has only
//! synchronous modes (table 16-2). In I2C mode UCTR, UCTXNACK, UCTXSTP,
//! UCTXSTT, UCBxSTAT, UCBxI2CIE and UCBxI2CSA change while UCSWRST is
//! clear.
//!
//! The registers are of an 8-bit peripheral module, which byte
//! instructions access, but UCBxI2COA and UCBxI2CSA, which are among the
//! 16-bit modules' and word instructions access (sections 17.4.8 and
//! 17.4.9). Another access faults.
//!
//! A master counts BRCLK in a clock domain of its own, so its pins change
//! at BRCLK's edges, whatever MCLK (see [`crate::bcs::Counting`]). A slave
//! follows MCLK.
//!
//! Not modelled, and a fault: an SMCLK that SCG1 stops, which USCI would
//! turn on again for the whole chip (sections 16.3.7 and 17.3.6). So is a
//! change of a master's BRCLK while it transfers, which SLAU144K does not
//! cover. Between transfers the master goes on with the new BRCLK, which the
//! basic clock module signals, see [`crate::bcs::CLOCK_CHANGED`], and an SCL
//! above fSCL faults as it would at the release from reset.
//!
//! What SLAU144K leaves unsettled faults too: a change of the
//! configuration while UCSWRST is clear, which section 16.3.1 says to make
//! with it set, a write to UCBxTXBUF in reset, a clear of UCOE by software,
//! which "will not function correctly", and clearing UCSWRST after the
//! interrupt enables or flags were written while it held them reset.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal as Told, Size};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Peripheral as Description};

use crate::bcs::{CLOCK_CHANGED, Counting, Line};
use crate::i2c::{self, I2c, Registers as I2cRegisters};
use crate::pin_clock::Counted;
use crate::port::Pins;
use crate::sfr::{IE2, IFG2, Shared};
use crate::spi::{Drivers, Family, Registers as SpiRegisters, Signal, Signals, Spi, ctl0, stat};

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

/// USCI_B0's bits of IFG2 and IE2, and where the I2C module keeps them.
const IFG2_FLAGS: [(u8, u16); 2] = [(RX, i2c::flags::RX0), (TX, i2c::flags::TX0)];

/// UCBxSTAT's flags, and UCBxI2CIE's enables at the same bits, and where the
/// I2C module keeps them.
const STAT_FLAGS: [(u8, u16); 4] = [
    (i2c::stat::UCALIFG, i2c::flags::AL),
    (i2c::stat::UCSTTIFG, i2c::flags::STT),
    (i2c::stat::UCSTPIFG, i2c::flags::STP),
    (i2c::stat::UCNACKIFG, i2c::flags::NACK),
];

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
    /// The flags of UCBxSTAT that hold no defined value, see [`crate::i2c`].
    unsettled: u8,
    /// The vectors of the receive and transmit interrupts.
    vectors: (u32, u32),
    /// SCG1 is set: SMCLK is off.
    smclk_off: bool,
    /// The module's clock domain.
    counting: Counting,
    spi: Spi,
    i2c: I2c,
}

pub type Usci = Async<Regs>;

/// USCI_B `description` of `device`, which reads its inputs from the pins
/// in `pins` and drives its SPI outputs with `drivers` and SCL and SDA with
/// `i2c_drivers`.
pub fn new(
    device: &Chip,
    description: &Description,
    pins: &Pins,
    drivers: Drivers,
    i2c_drivers: i2c::Drivers,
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
    let vector = |interrupt: &str| {
        let found = description.interrupts.iter().find(|i| i.name == interrupt);
        found.map(|i| i.number).ok_or(format!("{name} has no interrupt {interrupt}"))
    };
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
        unsettled: 0,
        vectors: (vector("rx")?, vector("tx")?),
        smclk_off: false,
        counting: Counting::default(),
        spi: Spi::new(Signals::of(device, name, pins), false),
        i2c: I2c::new(["SCL", "SDA"].map(|signal| Signal::of(device, name, signal, pins))),
    };
    Ok(Async::new(regs, move |cx| behaviour(cx, drivers, i2c_drivers)))
}

/// Keep the registers worked out and drive the outputs: again after a
/// write, after the core sleeps or wakes, after its clock changes, at the next
/// thing that happens, and at a change of an input.
async fn behaviour(cx: Cx<Regs>, drivers: Drivers, i2c_drivers: i2c::Drivers) {
    let (mut driven, mut i2c_driven) = (None, None);
    loop {
        let (wake, outputs, i2c_outputs, inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            regs.follow(bus);
            regs.publish(bus);
            let (spi_wake, outputs, mut inputs) = regs.spi_view(|spi, spi_regs| {
                (spi.next(spi_regs, bus), spi.outputs(spi_regs), spi.watched(spi_regs))
            });
            let i2c_wake = regs.i2c_view(bus, |i2c, i2c_regs| i2c.next(i2c_regs, bus));
            inputs.extend(regs.i2c.watched());
            let wake = [spi_wake, i2c_wake].into_iter().flatten().min();
            let wake = wake.map(|time| bus.clock.edge_at_or_after(time));
            (wake, outputs, regs.i2c.outputs(), inputs)
        });
        drivers.drive(outputs, &mut driven, |driver, drive| cx.drive(driver, drive));
        i2c_drivers.drive(i2c_outputs, &mut i2c_driven, |driver, drive| cx.drive(driver, drive));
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

    /// UCMODEx selects I2C mode.
    fn i2c_mode(&self) -> bool {
        self.ctl0 & ctl0::UCMODE == ctl0::UCMODE
    }

    /// Have the module's clock domain follow BRCLK while it is a master that
    /// counts it, and MCLK otherwise, as a slave's steps come at MCLK's
    /// edges.
    fn follow(&mut self, bus: &mut BusCx) {
        let counted = bus.shared::<Shared>().clocks.counted_tick(&self.name);
        let tick = counted.filter(|_| self.enabled() && self.master());
        self.counting.follow(tick, bus);
    }

    /// Tell the SFRs how USCI_B0's interrupts are routed and which state
    /// change flags request one.
    fn publish(&self, cx: &mut BusCx) {
        let i2c = self.i2c_mode();
        let shared = cx.shared_mut::<Shared>();
        shared.i2c = i2c;
        shared.i2c_state = i2c && self.stat & self.i2cie & i2c::stat::FLAGS != 0;
    }

    /// The I2C module's flags, those of them that hold no defined value,
    /// their enables, and when the core last entered the handlers of the
    /// receive and transmit interrupts, from IFG2, IE2, UCBxSTAT and
    /// UCBxI2CIE: see [`i2c::flags`].
    fn i2c_flags(&self, shared: &Shared) -> (u16, u16, u16, [Option<Time>; 2]) {
        let flags = widen(shared.sfr[IFG2], &IFG2_FLAGS) | widen(self.stat, &STAT_FLAGS);
        let undefined =
            widen(shared.undefined[IFG2], &IFG2_FLAGS) | widen(self.unsettled, &STAT_FLAGS);
        let ie = widen(shared.sfr[IE2], &IFG2_FLAGS) | widen(self.i2cie, &STAT_FLAGS);
        let entered = [self.vectors.0, self.vectors.1]
            .map(|vector| shared.entered.get(vector as usize).copied().flatten());
        (flags, undefined, ie, entered)
    }

    /// `f` with the I2C module, the registers it uses, and `cx`, whose
    /// flags in IFG2 and UCBxSTAT the module keeps.
    fn with_i2c<T>(
        &mut self,
        cx: &mut BusCx,
        f: impl FnOnce(&mut I2c, &mut I2cRegisters, &mut BusCx) -> T,
    ) -> T {
        let halted = self.halted();
        let (mut flags, mut undefined, ie, entered) = self.i2c_flags(cx.shared::<Shared>());
        let mut regs = I2cRegisters {
            ctl0: &mut self.ctl0,
            ctl1: &mut self.ctl1,
            br: self.br,
            stat: &mut self.stat,
            flags: &mut flags,
            undefined: &mut undefined,
            ie,
            entered,
            rxbuf: &mut self.rxbuf,
            txbuf: self.txbuf,
            own: [self.i2coa | i2c::UCOAEN, 0, 0, 0],
            mask: 0x3FF,
            addrx: &mut 0,
            i2csa: self.i2csa,
            ctlw1: 0,
            tbcnt: 0,
            spike: i2c::SPIKE,
            family: Family::Usci,
            halted,
            modclk: None,
            modclk_stopped: false,
        };
        let value = f(&mut self.i2c, &mut regs, cx);
        self.stat = self.stat & !i2c::stat::FLAGS | narrow(flags, &STAT_FLAGS);
        self.unsettled = narrow(undefined, &STAT_FLAGS);
        let shared = cx.shared_mut::<Shared>();
        let both = RX | TX;
        shared.sfr[IFG2] = shared.sfr[IFG2] & !both | narrow(flags, &IFG2_FLAGS);
        shared.undefined[IFG2] = shared.undefined[IFG2] & !both | narrow(undefined, &IFG2_FLAGS);
        value
    }

    /// `f` with the I2C module and a copy of the registers it uses.
    fn i2c_view<T>(&self, cx: &BusCx, f: impl FnOnce(&I2c, &I2cRegisters) -> T) -> T {
        let (mut ctl0, mut ctl1, mut stat, mut rxbuf) =
            (self.ctl0, self.ctl1, self.stat, self.rxbuf);
        let (mut flags, mut undefined, ie, entered) = self.i2c_flags(cx.shared::<Shared>());
        let regs = I2cRegisters {
            ctl0: &mut ctl0,
            ctl1: &mut ctl1,
            br: self.br,
            stat: &mut stat,
            flags: &mut flags,
            undefined: &mut undefined,
            ie,
            entered,
            rxbuf: &mut rxbuf,
            txbuf: self.txbuf,
            own: [self.i2coa | i2c::UCOAEN, 0, 0, 0],
            mask: 0x3FF,
            addrx: &mut 0,
            i2csa: self.i2csa,
            ctlw1: 0,
            tbcnt: 0,
            spike: i2c::SPIKE,
            family: Family::Usci,
            halted: self.halted(),
            modclk: None,
            modclk_stopped: false,
        };
        f(&self.i2c, &regs)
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

    /// `f` with the SPI, the registers it uses, and `cx`, whose flags in
    /// IFG2 are the SPI's.
    fn with_spi<T>(
        &mut self,
        cx: &mut BusCx,
        f: impl FnOnce(&mut Spi, &mut SpiRegisters, &mut BusCx) -> T,
    ) -> T {
        let halted = self.halted();
        let mut flags = cx.shared::<Shared>().flags((RX, TX));
        let before = flags;
        let mut regs = SpiRegisters {
            ctl0: self.ctl0,
            br: self.br,
            stat: &mut self.stat,
            rxbuf: &mut self.rxbuf,
            txbuf: self.txbuf,
            flags: &mut flags,
            family: Family::Usci,
            halted,
        };
        let value = f(&mut self.spi, &mut regs, cx);
        if flags != before {
            cx.shared_mut::<Shared>().flags_set((RX, TX), flags);
        }
        value
    }

    /// `f` with the SPI and a copy of the registers it uses.
    fn spi_view<T>(&self, f: impl FnOnce(&Spi, &SpiRegisters) -> T) -> T {
        let (mut stat, mut rxbuf, mut flags) = (self.stat, self.rxbuf, 0);
        let regs = SpiRegisters {
            ctl0: self.ctl0,
            br: self.br,
            stat: &mut stat,
            rxbuf: &mut rxbuf,
            txbuf: self.txbuf,
            flags: &mut flags,
            family: Family::Usci,
            halted: self.halted(),
        };
        f(&self.spi, &regs)
    }

    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match (self.enabled(), self.i2c_mode()) {
            (true, true) => {
                let to = cx.time();
                self.with_i2c(cx, |i2c, regs, cx| i2c.catch_up::<Shared>(regs, cx, to))
            }
            (true, false) => self.with_spi(cx, Spi::catch_up::<Shared>),
            (false, _) => Ok(()),
        }
    }

    /// Hold the module in reset, as setting UCSWRST does. Sections 16.3.1
    /// and 17.3.1: in I2C mode UCBxTXIFG holds no defined value after, see
    /// [`crate::i2c`].
    fn hold(&mut self, cx: &mut BusCx) {
        self.spi.stop();
        self.i2c.stop();
        self.unsettled = 0;
        let i2c = self.i2c_mode();
        self.stat &= if i2c { 0x80 } else { !(stat::UCOE | stat::UCFE) };
        let shared = cx.shared_mut::<Shared>();
        shared.sfr[IE2] &= !(RX | TX);
        shared.sfr[IFG2] = shared.sfr[IFG2] & !RX | TX;
        if i2c {
            shared.undefined[IFG2] |= TX;
        }
        shared.clocks.count(&self.name, None);
        self.i2c.tx_set(cx.time());
    }

    /// Check what the registers set up, as UCSWRST is cleared.
    fn check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let flags = shared.sfr[IFG2] | shared.undefined[IFG2] & TX;
        if shared.sfr[IE2] & (RX | TX) != 0 || flags & (RX | TX) != TX {
            return Err(PeripheralFault::Undefined {
                what: "clearing UCSWRST after USCI's interrupt enables or flags were written \
                       while it held them reset, which SLAU144K section 16.3.1 does not settle",
            });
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
                    what: "a master with UCSSELx = 0, UCLKI, which SLAU144K sections 16.4.2 and \
                           17.4.2 give USCI_B no pin for",
                });
            }
            if clock.is_some_and(|clock| clock.phase > cx.time()) {
                return Err(PeripheralFault::Unmodelled {
                    what: "USCI counting a clock whose crystal is starting",
                });
            }
        }
        match self.i2c_mode() {
            true => self.i2c_view(cx, |i2c, regs| i2c.check::<Shared>(regs, clock, cx)),
            false => self.spi_view(|_, regs| Spi::check(regs)),
        }
    }

    /// The address at which the basic clock module signals a change of
    /// BRCLK: the first register's.
    fn base(&self) -> u32 {
        self.registers.first().map_or(0, |&(addr, _)| addr)
    }

    /// Release the module from reset, as clearing UCSWRST does, and have the
    /// basic clock module keep BRCLK and signal a change of it.
    fn release(&mut self, cx: &mut BusCx) {
        let line = self.line();
        let clock = line.and_then(|line| cx.shared::<Shared>().clocks.get(line));
        let base = self.base();
        cx.shared_mut::<Shared>().clocks.follow(&self.name, line, base);
        match self.i2c_mode() {
            true => {
                let clock = clock.map(Counted::Line);
                self.with_i2c(cx, |i2c, regs, cx| i2c.start(regs, clock, cx));
            }
            false => self.with_spi(cx, |spi, regs, cx| spi.start(regs, clock, cx)),
        }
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

    /// A write of UCBxCTL0, which in reset may select I2C mode, which sets
    /// UCBxTXIFG. Section 17.3.7.1.
    fn ctl0_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ctl0 = self.configure(self.ctl0, value)?;
        if self.i2c_mode() {
            self.i2c.tx_set(cx.time());
            let shared = cx.shared_mut::<Shared>();
            shared.sfr[IFG2] |= TX;
            shared.undefined[IFG2] &= !TX;
        }
        Ok(())
    }

    fn ctl1_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let releasing = !self.enabled() && value & ctl1::UCSWRST == 0;
        let operating = if self.i2c_mode() { i2c::ctl1::OPERATING } else { 0 };
        let configured = !(ctl1::UCSWRST | operating);
        if self.enabled() && value & ctl1::UCSWRST == 0 && (self.ctl1 ^ value) & configured != 0 {
            return Err(CONFIGURING);
        }
        if self.enabled() && value & ctl1::UCSWRST == 0 && self.i2c_mode() {
            let old = std::mem::replace(&mut self.ctl1, value);
            return self.with_i2c(cx, |i2c, regs, cx| i2c.ctl1_write(old, regs, cx));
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

    fn stat_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.i2c_mode() {
            self.stat = value & i2c::stat::WRITABLE;
            self.unsettled = 0;
            return Ok(());
        }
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

    fn txbuf_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
        if self.i2c_mode() {
            self.txbuf = value;
            return self.with_i2c(cx, I2c::txbuf_write);
        }
        // "The MSB of UCxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.ctl0 & ctl0::UC7BIT != 0 { value & 0x7F } else { value };
        self.with_spi(cx, Spi::txbuf_write);
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = self.register_read(register, cx);
        self.publish(cx);
        value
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
        let written = self.register_write(register, value, cx);
        self.publish(cx);
        written
    }
}

impl Regs {
    fn register_read(
        &mut self,
        register: Register,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let value = match register {
            Register::Stat if self.i2c_mode() => {
                if self.unsettled & i2c::stat::UCSTTIFG != 0 {
                    cx.report(Finding::undefined_register(cx.time(), "UCBxSTAT's UCSTTIFG"));
                }
                self.stat | self.i2c.status()
            }
            Register::Rxbuf if self.enabled() && self.i2c_mode() => {
                let (value, wake) = self.with_i2c(cx, I2c::rxbuf_read)?;
                if wake {
                    cx.wake();
                }
                value
            }
            Register::Ctl0 => self.ctl0,
            Register::Ctl1 => self.ctl1,
            Register::Br0 => self.br as u8,
            Register::Br1 => (self.br >> 8) as u8,
            Register::I2cie => self.i2cie,
            Register::Stat => self.stat | u8::from(self.spi.busy()),
            Register::Rxbuf if self.enabled() => self.with_spi(cx, Spi::rxbuf_read),
            Register::Rxbuf => self.rxbuf,
            Register::Txbuf => self.txbuf,
            Register::I2coa => return Ok(self.i2coa.into()),
            Register::I2csa => return Ok(self.i2csa.into()),
        };
        Ok(value.into())
    }

    fn register_write(
        &mut self,
        register: Register,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (value, wide) = (value as u8, value as u16);
        match register {
            Register::Ctl0 => self.ctl0_write(value, cx)?,
            Register::Ctl1 => self.ctl1_write(value, cx)?,
            Register::Br0 => {
                let low = self.configure(self.br as u8, value)?;
                self.br = self.br & 0xFF00 | u16::from(low);
            }
            Register::Br1 => {
                let high = self.configure((self.br >> 8) as u8, value)?;
                self.br = self.br & 0x00FF | u16::from(high) << 8;
            }
            Register::I2cie => {
                let unsettled = self.unsettled & i2c::stat::UCSTTIFG != 0;
                if unsettled && value & !self.i2cie & i2c::UCSTTIE != 0 {
                    return Err(i2c::unsettled_stt());
                }
                self.i2cie = value;
            }
            Register::Stat => self.stat_write(value)?,
            Register::Rxbuf => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to UCBxRXBUF, which SLAU144K table 16-2 makes read-only",
                });
            }
            Register::Txbuf => self.txbuf_write(value, cx)?,
            Register::I2coa => self.i2coa = self.configure(self.i2coa, wide)?,
            Register::I2csa => self.i2csa = wide,
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// BRCLK changed, [`CLOCK_CHANGED`]: work the module out up to now, and
    /// have a master go on with the new one, unless it transfers. A slave
    /// does not count BRCLK.
    fn signal(&mut self, signal: Told, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal != CLOCK_CHANGED || !self.enabled() || !self.master() {
            return Ok(());
        }
        self.catch_up(cx)?;
        let clock = self.line().and_then(|line| cx.shared::<Shared>().clocks.get(line));
        let busy = self.spi_view(Spi::needs_clock) || self.i2c_view(cx, I2c::needs_clock);
        if busy {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of BRCLK while a USCI master transfers",
            });
        }
        if clock.is_some_and(|clock| clock.phase > cx.time()) {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI counting a clock whose crystal is starting",
            });
        }
        if self.i2c_mode() {
            self.i2c_view(cx, |i2c, regs| i2c.check::<Shared>(regs, clock, cx))?;
        }
        self.spi.retime(clock, true);
        self.i2c.retime(clock.map(Counted::Line), true);
        Ok(())
    }

    /// SCG1 is bit 3 of the mode, see [`crate::chip`]. It stops SMCLK,
    /// which USCI would turn on again while it is busy.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let smclk_off = mode.is_some_and(|mode| mode & 0b1000 != 0);
        if smclk_off == self.smclk_off {
            return Ok(false);
        }
        self.catch_up(cx)?;
        let busy = self.spi_view(Spi::needs_clock) || self.i2c_view(cx, I2c::needs_clock);
        if smclk_off && busy && self.line() == Some(Line::Smclk) {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI keeping SMCLK on, which SCG1 stops, while it is busy",
            });
        }
        self.smclk_off = smclk_off;
        Ok(true)
    }
}

/// The flags of `byte`, at the bits that `map` gives, where the I2C module
/// keeps them.
fn widen(byte: u8, map: &[(u8, u16)]) -> u16 {
    map.iter().filter(|&&(bit, _)| byte & bit != 0).fold(0, |all, &(_, flag)| all | flag)
}

/// The bits of `map` that the I2C module's flags `flags` set.
fn narrow(flags: u16, map: &[(u8, u16)]) -> u8 {
    map.iter().filter(|&&(_, flag)| flags & flag != 0).fold(0, |all, &(bit, _)| all | bit)
}

#[cfg(test)]
mod tests;
