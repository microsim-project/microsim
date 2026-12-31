//! The enhanced universal serial communication interface B, eUSCI_B, in SPI
//! mode, SLAU445I chapter 23, and in I2C mode, UCMODEx = 11b, chapter 24. Also
//! SLASE59F section 6.10.8.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which hand the SPI mode to [`crate::spi`] and the
//! I2C mode to [`crate::i2c`] with the registers they use. Their bits are where
//! USCI_B's are: UCBxCTLW0's high byte is UCBxCTL0 and its low byte UCBxCTL1.
//!
//! UCSSELx selects BRCLK for a master: 10b and 11b select SMCLK, SLASE59F
//! table 6-7, which the module counts in a clock domain of its own, 01b
//! MODCLK, which runs at fMODOSC, and 00b in I2C mode UCLKI, the rising edges
//! at UCBxCLK while its port gives the pin to the module, of a clock or of
//! pulses that the board drives there (see [`crate::pin_clock::Rises`]). A
//! UCLKI above feUSCI, 16 MHz in table 5-19, is a finding, as is a pulse
//! shorter than such a clock's, or a period of SCL that UCLKI's pulses make
//! shorter than fSCL allows. No low-power mode stops it. While UCBxCLK carries
//! pulses, SCL and SDA change at their rises, between MCLK's edges. A
//! character that the master shifts on SMCLK from the DCO before the FLL has
//! locked is a finding, as its time is not known: see [`crate::fr2xx::cs`].
//! In a low-power mode the master requests its clock while it is busy,
//! SLAU445I sections 23.3.7 and 24.3.10, which SMCLKREQEN grants, section
//! 3.2.12. A slave needs no clock.
//!
//! UCSWRST holds the module in reset, set by a PUC. In SPI mode a set of it
//! clears UCRXIE, UCTXIE, UCRXIFG, UCOE and UCFE and sets UCTXIFG, section
//! 23.3.1. In I2C mode it clears UCBxIE, UCBxIFG and UCBxSTATW, section
//! 24.3.1: the model clears them at each write of UCBxCTLW0 that leaves
//! UCSWRST set in I2C mode, so that UCBxIFG's reset value, 2A02h in table
//! 24-3, does not reach I2C mode, where table 24-19 and figure 24-32 give
//! other values for UCTXIFG0 and UCTXIFG2.
//!
//! # I2C mode
//!
//! What eUSCI_B has that USCI_B's I2C mode has not:
//!
//! - UCETXINT sets UCTXIFG0 at each START of a slave, SLAU445I section
//!   24.3.11.2, and not as its address comes. A slave transmitter whose
//!   UCBxTXBUF was written by then acknowledges its address at once, and sends
//!   the character.
//! - UCSWACK holds SCL low after an address that matches UCBxI2COA0, with
//!   UCSTTIFG set and, for a transmitter, UCTXIFG0, until UCBxCTL1 is written:
//!   with UCTXACK set the slave acknowledges the address, and without it
//!   answers it with a NACK and waits for the next START. UCTXACK clears itself
//!   at the end of the acknowledge. Section 24.3.9.2 and table 24-4.
//! - UCCLTOx sets UCCLTOIFG once SCL has been low for 135000, 150000 or 165000
//!   cycles of MODCLK, once each time it falls, while the module is master or
//!   an addressed slave. Section 24.3.7.3 and table 24-5.
//!
//! # Interrupts
//!
//! UCBxIFG's flags request the module's one interrupt with their enables in
//! UCBxIE. UCBxIV gives the enabled flag first in priority. In SPI mode that
//! is UCRXIFG 02h or UCTXIFG 04h, and "Any access, read or write, of the
//! UCxIV register automatically resets the highest-pending interrupt flag",
//! section 23.3.8.3. In I2C mode it is UCALIFG 02h, UCNACKIFG 04h, UCSTTIFG
//! 06h, UCSTPIFG 08h, UCRXIFG3 0Ah to UCTXIFG0 18h, UCBCNTIFG 1Ah, UCCLTOIFG
//! 1Ch or UCBIT9IFG 1Eh: a read clears that flag and a write all that are
//! enabled, section 24.3.11.5. A clear of UCALIFG clears UCTXIFG0 to
//! UCTXIFG3, section 24.3.11.1.
//!
//! The registers are words. Byte accesses reach UCBxCTLW0, UCBxBRW and
//! UCBxSTATW, which tables 23-11 and 24-3 name by their bytes too: a byte
//! access to another register faults. UCBxSTATW's high byte is the byte
//! counter in I2C mode.
//!
//! # Errata
//!
//! SLAZ664S USCI47: clearing UCSWRST of an SPI slave with UCCKPH set while
//! UCxCLK is not at its idle level makes it send wrongly, and is undefined.
//! USCI50: writing UCxTXBUF while UCxSTE holds a 4-pin master inactive is
//! too. USCI45, the clock stretching of an SPI master whose UCxCLK is
//! asynchronous to MCLK, arises on MODCLK, which no MCLK comes from: each
//! character that such a master starts is a finding. SMCLK comes from MCLK's
//! source. The errata name none of I2C mode.
//!
//! # Not modelled
//!
//! A fault: UCSTEM, the slave enable that a 4-pin SPI master drives, and what
//! [`crate::i2c`] gives. What SLAU445I leaves unsettled faults too: UCETXINT in
//! master mode or with UCBxI2COA1 to UCBxI2COA3 enabled, which table 24-5 rules
//! out, UCSWACK with a 10-bit own address or for the general call, UCTXACK set
//! while no address waits for it, a clock low time-out while a slave takes an
//! address, or that counts MODCLK through LPM3 or LPM4, which SLASE59F table
//! 6-1 has it off in, as does a master on MODCLK that is busy then, with
//! MODOSCREQEN, which would grant its request, without a model, a change of the
//! configuration while UCSWRST is clear, which sections 23.3.1 and 24.3.1 say
//! to make with it set, a write to UCBxTXBUF in reset, a write to UCBxSTATW in
//! I2C mode, which table 24-3 makes read-only, and clearing UCSWRST after
//! UCBxIE or UCBxIFG were written while it held them reset. A read of UCBxIFG
//! while a flag holds no defined value, see [`crate::i2c`], is a finding, and
//! enabling its interrupt faults. So does a change of SMCLK, or of whether it
//! runs, while a master transfers, which SLAU445I does not cover. Between
//! transfers the master goes on with the new SMCLK, which the clock system
//! signals: see [`crate::bcs::CLOCK_CHANGED`].

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal as Told, Size};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Peripheral as Description};

use super::cs::Line;
use super::sys::Shared;
use super::{lane_read, lane_write};
use crate::bcs::{self, CLOCK_CHANGED, Counting, Tick};
use crate::i2c::{self, I2c, Registers as I2cRegisters, ctlw1, flags};
use crate::pin_clock::{Counted, Limit, Rises};
use crate::port::{Pin, Pins, Shared as _};
use crate::spi::{Drivers, Family, Registers as SpiRegisters, Signal, Signals, Spi, ctl0, stat};
use crate::timer_a::Shared as _;

/// UCBxCTLW0's low byte's bits in SPI mode. SLAU445I section 23.5.1.
pub mod ctl1 {
    pub const UCSSEL: u8 = 0xC0;
    pub const UCSSEL_ACLK: u8 = 0x40;
    pub const UCSTEM: u8 = 0x02;
    pub const UCSWRST: u8 = 0x01;
}

/// UCBxCTLW0's high byte's bit 12, which I2C mode reserves. SLAU445I section
/// 24.4.1.
const I2C_RESERVED: u8 = 0x10;

/// UCBxSTATW's bits in SPI mode. SLAU445I section 23.5.3.
const STAT: u8 = stat::UCLISTEN | stat::UCFE | stat::UCOE;
/// UCRXIFG and UCTXIFG, and their enables. SLAU445I sections 23.5.6 and
/// 23.5.7.
const RX: u16 = 0x0001;
const TX: u16 = 0x0002;
/// The bits of UCBxIE and UCBxIFG in I2C mode. SLAU445I sections 24.4.15 and
/// 24.4.16.
const I2C_FLAGS: u16 = 0x7FFF;

/// The flags of I2C mode in the order of UCBxIV's priority. SLAU445I
/// section 24.4.17.
const I2C_PRIORITY: [u16; 15] = [
    flags::AL,
    flags::NACK,
    flags::STT,
    flags::STP,
    flags::rx(3),
    flags::tx(3),
    flags::rx(2),
    flags::tx(2),
    flags::rx(1),
    flags::tx(1),
    flags::RX0,
    flags::TX0,
    flags::BCNT,
    flags::CLTO,
    flags::BIT9,
];

/// The longest spike that the input filter suppresses with each UCGLITx,
/// SLASE59F table 5-19's tSP.
const SPIKES: [Time; 4] =
    [Time::from_ns(600), Time::from_ns(300), Time::from_ns(150), Time::from_ns(75)];

/// What a change of the configuration while UCSWRST is clear faults with.
const CONFIGURING: PeripheralFault = PeripheralFault::Undefined {
    what: "a change of eUSCI_B's configuration while UCSWRST is clear, which SLAU445I sections \
           23.3.1 and 24.3.1 say to make with it set",
};

/// What a finding of the module names as having noticed it.
const BY: &str = "eUSCI_B";
/// What names UCLKI in a finding.
const BY_UCLKI: &str = "eUSCI_B's UCLKI";

/// What the finding of SLAZ664S USCI45 names: an SPI master on MODCLK, which
/// is asynchronous to MCLK, may stretch the high phase of a character's first
/// bit "significantly". The character still goes out whole.
pub(crate) const USCI45: &str = "SLAZ664S USCI45, an SPI master on MODCLK, asynchronous to MCLK, \
                                 which may stretch the clock's high phase of the first bit";

/// SCG1 in the low-power mode, SR's bits 7:4 shifted down, which stops
/// MODCLK in LPM3 and LPM4, SLASE59F table 6-1.
const SCG1: u32 = 0b1000;

/// A register of eUSCI_B.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Ctlw0,
    Ctlw1,
    Brw,
    Statw,
    Tbcnt,
    Rxbuf,
    Txbuf,
    /// UCBxI2COA0 to UCBxI2COA3.
    I2coa(usize),
    Addrx,
    Addmask,
    I2csa,
    Ie,
    Ifg,
    Iv,
}

impl Register {
    /// The register that the description names `name`, of eUSCI_B `n`, such
    /// as UCB0CTLW0.
    fn named(n: &str, name: &str) -> Option<Register> {
        Some(match name.strip_prefix("UCB")?.strip_prefix(n)? {
            "CTLW0" => Register::Ctlw0,
            "CTLW1" => Register::Ctlw1,
            "BRW" => Register::Brw,
            "STATW" => Register::Statw,
            "TBCNT" => Register::Tbcnt,
            "RXBUF" => Register::Rxbuf,
            "TXBUF" => Register::Txbuf,
            "I2COA0" => Register::I2coa(0),
            "I2COA1" => Register::I2coa(1),
            "I2COA2" => Register::I2coa(2),
            "I2COA3" => Register::I2coa(3),
            "ADDRX" => Register::Addrx,
            "ADDMASK" => Register::Addmask,
            "I2CSA" => Register::I2csa,
            "IE" => Register::Ie,
            "IFG" => Register::Ifg,
            "IV" => Register::Iv,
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
    ctlw1: u16,
    /// UCBRx.
    brw: u16,
    /// UCBxSTATW's low byte, without what the SPI or I2C module gives.
    stat: u8,
    tbcnt: u8,
    rxbuf: u8,
    txbuf: u8,
    i2coa: [u16; 4],
    addrx: u16,
    addmask: u16,
    i2csa: u16,
    ie: u16,
    ifg: u16,
    /// The flags of UCBxIFG that hold no defined value.
    undefined: u16,
    /// BRCLK, while UCSWRST is clear in master mode.
    clock: Option<Counted>,
    /// The time up to which what UCBxCLK reads is checked, while the I2C
    /// master counts it.
    uclki_seen: Time,
    /// MODCLK, which an I2C master may count and the clock low time-out
    /// does, from when UCSWRST is first cleared.
    modclk: Option<Tick>,
    /// The low-power mode, SR's bits 7:4 shifted down, while the core
    /// sleeps.
    mode: u32,
    /// The module's clock domain.
    counting: Counting,
    /// UCBxCLK, which UCLKI comes from, and the fastest clock it may carry.
    uclki: (Signal, Limit),
    spi: Spi,
    i2c: I2c,
}

pub type EusciB = Async<Regs>;

/// eUSCI_B `description` of `device`, which reads its inputs from the pins
/// in `pins` and drives its SPI outputs with `drivers` and SCL and SDA with
/// `i2c_drivers`. UCLKI may run up to `limit`.
pub fn new(
    device: &Chip,
    description: &Description,
    pins: &Pins,
    (drivers, limit): (Drivers, Limit),
    i2c_drivers: i2c::Drivers,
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
        ctlw1: 0,
        brw: 0,
        stat: 0,
        tbcnt: 0,
        rxbuf: 0,
        txbuf: 0,
        i2coa: [0; 4],
        addrx: 0,
        addmask: 0x3FF,
        i2csa: 0,
        ie: 0,
        ifg: TX,
        undefined: 0,
        clock: None,
        uclki_seen: Time::ZERO,
        modclk: None,
        mode: 0,
        counting: Counting::default(),
        uclki: (Signal::of(device, name, "CLK", pins), limit),
        spi: Spi::new(Signals::of(device, name, pins), false),
        i2c: I2c::new(["SCL", "SDA"].map(|signal| Signal::of(device, name, signal, pins))),
    };
    // The function runs at a change of UCBxCLK between the chip's edges, for
    // a step of the I2C master at a rise of UCLKI while it carries pulses.
    Ok(Async::new(regs, move |cx| behaviour(cx, drivers, i2c_drivers)).between_edges())
}

/// Keep the registers worked out and drive the outputs: again after a write,
/// after the core sleeps or wakes, after its clock changes, at the next thing
/// that happens, and at a change of an input.
async fn behaviour(cx: Cx<Regs>, drivers: Drivers, i2c_drivers: i2c::Drivers) {
    let (mut driven, mut i2c_driven) = (None, None);
    let mut pulses = false;
    loop {
        // Only the I2C master on UCLKI's pulses runs between the chip's edges.
        if !pulses && cx.early() {
            cx.edge().await;
        }
        let (wake, outputs, i2c_outputs, inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            regs.uclki_check(bus);
            regs.counting.follow(regs.clock.and_then(|clock| clock.tick(bus.nets)), bus);
            pulses = regs.on_pulses();
            let uclki = regs.uclki_pin().map(|pin| pin.net);
            let (next, outputs, mut inputs) = regs.spi_view(|spi, spi_regs| {
                (spi.next(spi_regs, bus), spi.outputs(spi_regs), spi.watched(spi_regs))
            });
            let i2c_next = regs.i2c_view(|i2c, i2c_regs| i2c.next(i2c_regs, bus));
            inputs.extend(regs.i2c.watched());
            let next = [next, i2c_next].into_iter().flatten().min();
            let wake = next.map(|time| bus.clock.edge_at_or_after(time));
            (wake, outputs, regs.i2c.outputs(), (inputs, uclki))
        });
        let (inputs, uclki) = inputs;
        drivers.drive(outputs, &mut driven, |driver, drive| cx.drive(driver, drive));
        i2c_drivers.drive(i2c_outputs, &mut i2c_driven, |driver, drive| match pulses {
            true => cx.pass_on(driver, drive),
            false => cx.drive(driver, drive),
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        // Between the chip's edges, a step before the next edge waits for it.
        let waits = waits.chain(wake.map(|cycle| match cycle <= cx.now() {
            true => cx.edge(),
            false => cx.until(cycle),
        }));
        let waits = waits.chain(uclki.map(|net| cx.wave_changed(net)));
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

    /// Whether BRCLK is MODCLK: a master with UCSSELx = 01b, SLASE59F table
    /// 6-7.
    fn on_modclk(&self) -> bool {
        self.master() && self.ctl1 & ctl1::UCSSEL == ctl1::UCSSEL_ACLK
    }

    /// Whether BRCLK is UCLKI: an I2C master with UCSSELx = 00b, SLAU445I
    /// table 24-4.
    fn on_uclki(&self) -> bool {
        self.master() && self.i2c_mode() && self.ctl1 & ctl1::UCSSEL == 0
    }

    /// BRCLK is stopped by the low-power mode `mode`: SMCLK as the clock
    /// system has it, MODCLK in LPM3 and LPM4, and UCLKI in none.
    fn stopped(&self, cx: &BusCx, mode: u32) -> bool {
        match () {
            _ if self.on_modclk() => mode & SCG1 != 0,
            _ if self.on_uclki() => false,
            _ => Regs::halted(cx, mode),
        }
    }

    /// UCLKI, the rises at UCBxCLK, which its port has to give the module,
    /// and a finding of what it reads now.
    fn uclki(&self, cx: &BusCx) -> Result<(Rises, Option<Finding<()>>), PeripheralFault> {
        let (Signal { name, pin }, limit) = &self.uclki;
        let Some(pin) = *pin else {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_B counting UCLKI, which no pin of the package carries",
            });
        };
        if !cx.shared::<Shared>().inputs().contains(name) {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_B counting UCLKI at a pin that its port does not give to eUSCI_B",
            });
        }
        let rises = Rises(pin);
        Ok((rises, rises.check_at(cx.nets, limit, (cx.time(), BY_UCLKI))))
    }

    /// The pin of UCLKI, while the I2C master counts it.
    fn uclki_pin(&self) -> Option<Pin> {
        self.uclki.0.pin.filter(|_| self.enabled() && self.on_uclki())
    }

    /// Report what is wrong with what UCBxCLK has read since it was last
    /// looked at, while the I2C master counts it.
    fn uclki_check(&mut self, cx: &mut BusCx) {
        let Some(pin) = self.uclki_pin() else { return };
        let (from, to) = (self.uclki_seen, self.now(cx));
        if to <= from {
            return;
        }
        for finding in Rises(pin).check(cx.nets, &self.uclki.1, (from, to), BY_UCLKI) {
            cx.report(finding);
        }
        self.uclki_seen = to;
    }

    /// Whether the I2C master counts UCLKI while it carries pulses, between
    /// the chip's edges.
    fn on_pulses(&self) -> bool {
        self.uclki_pin().is_some() && self.counting.on_chip_clock()
    }

    /// The time up to which to work the module out: the moment being
    /// processed while the I2C master counts UCLKI's pulses, as the function
    /// runs between the chip's edges, and the edge otherwise.
    fn now(&self, cx: &BusCx) -> Time {
        if self.on_pulses() { cx.moment() } else { cx.time() }
    }

    /// What a master that needs BRCLK while the low-power mode stops it
    /// faults with.
    fn stopped_fault(&self, what: &'static str) -> PeripheralFault {
        match self.on_modclk() {
            true => PeripheralFault::Undefined {
                what: "an eUSCI_B master on MODCLK in LPM3 or LPM4, which SLASE59F table 6-1 has \
                       MODCLK off in",
            },
            false => PeripheralFault::Unmodelled { what },
        }
    }

    /// A master's BRCLK, and the line of the clock system it is on: MODCLK,
    /// which is on none, or SMCLK.
    fn brclk(&self, cx: &BusCx) -> (Tick, Option<Line>) {
        let clocks = &cx.shared::<Shared>().clocks;
        match self.on_modclk() {
            true => (clocks.modclk, None),
            false => (clocks.get(Line::Smclk), Some(Line::Smclk)),
        }
    }

    /// `f` with the SPI, the registers it uses, and `cx`.
    fn with_spi<T>(
        &mut self,
        cx: &mut BusCx,
        f: impl FnOnce(&mut Spi, &mut SpiRegisters, &mut BusCx) -> T,
    ) -> T {
        let halted = self.master() && self.stopped(cx, self.mode);
        let mut flags = (self.ifg & (RX | TX)) as u8;
        let mut regs = SpiRegisters {
            ctl0: self.ctl0,
            br: self.brw,
            stat: &mut self.stat,
            rxbuf: &mut self.rxbuf,
            txbuf: self.txbuf,
            flags: &mut flags,
            family: Family::Eusci,
            halted,
        };
        let value = f(&mut self.spi, &mut regs, cx);
        self.ifg = self.ifg & !(RX | TX) | u16::from(flags);
        value
    }

    /// `f` with the SPI and a copy of the registers it uses.
    fn spi_view<T>(&self, f: impl FnOnce(&Spi, &SpiRegisters) -> T) -> T {
        let (mut stat, mut rxbuf) = (self.stat, self.rxbuf);
        let mut flags = (self.ifg & (RX | TX)) as u8;
        let regs = SpiRegisters {
            ctl0: self.ctl0,
            br: self.brw,
            stat: &mut stat,
            rxbuf: &mut rxbuf,
            txbuf: self.txbuf,
            flags: &mut flags,
            family: Family::Eusci,
            halted: false,
        };
        f(&self.spi, &regs)
    }

    /// `f` with the I2C module, the registers it uses, and `cx`.
    fn with_i2c<T>(
        &mut self,
        cx: &mut BusCx,
        f: impl FnOnce(&mut I2c, &mut I2cRegisters, &mut BusCx) -> T,
    ) -> T {
        let halted = self.master() && self.stopped(cx, self.mode);
        let mut regs = I2cRegisters {
            ctl0: &mut self.ctl0,
            ctl1: &mut self.ctl1,
            br: self.brw,
            stat: &mut self.stat,
            flags: &mut self.ifg,
            undefined: &mut self.undefined,
            ie: self.ie,
            entered: [None; 2],
            rxbuf: &mut self.rxbuf,
            txbuf: self.txbuf,
            own: self.i2coa,
            mask: self.addmask,
            addrx: &mut self.addrx,
            i2csa: self.i2csa,
            ctlw1: self.ctlw1,
            tbcnt: self.tbcnt,
            spike: SPIKES[usize::from(self.ctlw1 & ctlw1::UCGLIT)],
            family: Family::Eusci,
            halted,
            modclk: self.modclk,
            modclk_stopped: self.mode & SCG1 != 0,
        };
        f(&mut self.i2c, &mut regs, cx)
    }

    /// `f` with the I2C module and a copy of the registers it uses.
    fn i2c_view<T>(&self, f: impl FnOnce(&I2c, &I2cRegisters) -> T) -> T {
        let (mut ctl0, mut ctl1, mut stat, mut rxbuf) =
            (self.ctl0, self.ctl1, self.stat, self.rxbuf);
        let (mut ifg, mut undefined, mut addrx) = (self.ifg, self.undefined, self.addrx);
        let regs = I2cRegisters {
            ctl0: &mut ctl0,
            ctl1: &mut ctl1,
            br: self.brw,
            stat: &mut stat,
            flags: &mut ifg,
            undefined: &mut undefined,
            ie: self.ie,
            entered: [None; 2],
            rxbuf: &mut rxbuf,
            txbuf: self.txbuf,
            own: self.i2coa,
            mask: self.addmask,
            addrx: &mut addrx,
            i2csa: self.i2csa,
            ctlw1: self.ctlw1,
            tbcnt: self.tbcnt,
            spike: SPIKES[usize::from(self.ctlw1 & ctlw1::UCGLIT)],
            family: Family::Eusci,
            halted: false,
            modclk: self.modclk,
            modclk_stopped: self.mode & SCG1 != 0,
        };
        f(&self.i2c, &regs)
    }

    /// Whether the master needs BRCLK.
    fn needs_clock(&self) -> bool {
        self.spi_view(Spi::needs_clock) || self.i2c_view(I2c::needs_clock)
    }

    /// Work the module out up to `cx`'s time. A character under way on
    /// SMCLK whose frequency is not known is a finding.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Ok(());
        }
        let to = self.now(cx);
        match self.i2c_mode() {
            true => self.with_i2c(cx, |i2c, regs, cx| i2c.catch_up::<Shared>(regs, cx, to))?,
            false => self.with_spi(cx, Spi::catch_up::<Shared>)?,
        }
        let known = self.on_modclk()
            || self.on_uclki()
            || cx.shared::<Shared>().clocks.known_at(Line::Smclk, cx.time());
        if self.needs_clock() && !known {
            cx.report(Finding::unknown_frequency(cx.time(), BY));
        }
        Ok(())
    }

    /// The enabled flag first in priority, and what UCBxIV reads for it: in
    /// SPI mode twice its bit's number and 2, section 23.5.8, and in I2C mode
    /// twice its place in the priority and 2, section 24.4.17.
    fn iv(&self) -> Option<(u16, u16)> {
        let pending = self.ifg & self.ie;
        if !self.i2c_mode() {
            let bit = (pending != 0).then(|| pending.trailing_zeros() as u16)?;
            return Some((1 << bit, 2 * bit + 2));
        }
        let place = I2C_PRIORITY.iter().position(|&flag| pending & flag != 0)?;
        Some((I2C_PRIORITY[place], 2 * place as u16 + 2))
    }

    /// Clear the enabled flag first in priority, as a read of UCBxIV, and in
    /// SPI mode a write, does, and give what it read.
    fn iv_take(&mut self) -> u16 {
        let Some((flag, iv)) = self.iv() else { return 0 };
        self.flags_clear(flag);
        iv
    }

    /// Clear the flags `bits`, which gives them a value. In I2C mode a clear
    /// of UCALIFG clears UCTXIFG0 to UCTXIFG3, SLAU445I section 24.3.11.1.
    fn flags_clear(&mut self, bits: u16) {
        let cleared = self.ifg & bits;
        let bits = match self.i2c_mode() && cleared & flags::AL != 0 {
            true => bits | flags::TX,
            false => bits,
        };
        self.ifg &= !bits;
        self.undefined &= !bits;
    }

    // ---- configuration ----

    /// Hold the module in reset, as setting UCSWRST does. Section 23.3.1.
    fn hold(&mut self, cx: &mut BusCx) {
        self.clock = None;
        self.spi.stop();
        self.i2c.stop();
        self.stat &= !(stat::UCOE | stat::UCFE);
        self.ie &= !(RX | TX);
        self.ifg = self.ifg & !RX | TX;
        cx.shared_mut::<Shared>().clocks.count(&self.name, None);
    }

    /// Clear UCBxIE, UCBxIFG and UCBxSTATW, as UCSWRST in I2C mode does.
    /// Section 24.3.1.
    fn i2c_reset(&mut self) {
        (self.ie, self.ifg, self.undefined, self.stat) = (0, 0, 0, 0);
    }

    /// Check what the registers set up, as UCSWRST is cleared.
    fn check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.ctl0 & ctl0::UCSYNC == 0 {
            return Err(PeripheralFault::Undefined {
                what: "UCSYNC clear, which eUSCI_B has no asynchronous mode for",
            });
        }
        if self.i2c_mode() {
            return self.i2c_check(cx);
        }
        if self.ie & (RX | TX) != 0 || self.ifg & (RX | TX) != TX {
            return Err(PeripheralFault::Undefined {
                what: "clearing UCSWRST after eUSCI_B's UCRXIE, UCTXIE, UCRXIFG or UCTXIFG were \
                       written while it held them reset, which SLAU445I section 23.3.1 does not \
                       settle",
            });
        }
        if self.master() {
            if self.ctl1 & ctl1::UCSSEL == 0 {
                return Err(PeripheralFault::Undefined {
                    what: "an SPI master with UCSSELx = 00b, which SLAU445I table 23-12 reserves",
                });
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

    /// Check what the registers set up in I2C mode, as UCSWRST is cleared.
    fn i2c_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.ie != 0 || self.ifg != 0 {
            return Err(PeripheralFault::Undefined {
                what: "clearing UCSWRST after eUSCI_B's UCBxIE or UCBxIFG were written while it \
                       held them reset in I2C mode, which SLAU445I section 24.3.1 does not settle",
            });
        }
        // UCLKI's pulses are checked period by period, by the I2C module.
        let clock = match self.on_uclki() {
            true => Counted::Pin(self.uclki(cx)?.0).tick(cx.nets),
            false => self.master().then(|| self.brclk(cx).0),
        };
        self.i2c_view(|i2c, regs| i2c.check::<Shared>(regs, clock, cx))
    }

    /// The address at which the clock system signals a change of SMCLK: the
    /// first register's.
    fn base(&self) -> u32 {
        self.registers.first().map_or(0, |&(addr, _)| addr)
    }

    /// Release the module from reset, as clearing UCSWRST does, and have the
    /// clock system keep BRCLK, which a slave has not, and signal a change of
    /// it.
    fn release(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (master, base) = (self.master(), self.base());
        let (brclk, line) = match self.on_uclki() {
            true => {
                let (rises, finding) = self.uclki(cx)?;
                if let Some(finding) = finding {
                    cx.report(finding);
                }
                self.uclki_seen = cx.time();
                (Counted::Pin(rises), None)
            }
            false => {
                let (tick, line) = self.brclk(cx);
                (Counted::Line(tick), line)
            }
        };
        let shared = cx.shared_mut::<Shared>();
        self.clock = master.then_some(brclk);
        self.modclk = Some(shared.clocks.modclk);
        shared.clocks.follow(&self.name, line.filter(|_| master), base);
        let clock = self.clock;
        match self.i2c_mode() {
            true => self.with_i2c(cx, |i2c, regs, cx| i2c.start(regs, clock, cx)),
            false => {
                let tick = clock.and_then(Counted::line);
                self.with_spi(cx, |spi, regs, cx| spi.start(regs, tick, cx));
            }
        }
        Ok(())
    }

    /// A write of UCBxCTLW0. While UCSWRST is clear, I2C mode's UCTR,
    /// UCTXNACK, UCTXSTP, UCTXSTT and UCTXACK may change, see
    /// [`crate::i2c`], and nothing else.
    fn ctlw0_write(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (high, low) = ((value >> 8) as u8, value as u8);
        let (high, low) = match high & ctl0::UCMODE == ctl0::UCMODE {
            true => (high & !I2C_RESERVED, low),
            false => (high, low & (ctl1::UCSSEL | ctl1::UCSTEM | ctl1::UCSWRST)),
        };
        let releasing = !self.enabled() && low & ctl1::UCSWRST == 0;
        let staying = self.enabled() && low & ctl1::UCSWRST == 0;
        let operating = match self.i2c_mode() {
            true => i2c::ctl1::OPERATING | i2c::ctl1::UCTXACK,
            false => 0,
        };
        if staying && (high != self.ctl0 || (low ^ self.ctl1) & !operating != 0) {
            return Err(CONFIGURING);
        }
        let old = (self.ctl0, self.ctl1);
        (self.ctl0, self.ctl1) = (high, low);
        if staying && self.i2c_mode() {
            return self.with_i2c(cx, |i2c, regs, cx| i2c.ctl1_write(old.1, regs, cx));
        }
        if releasing {
            if let Err(fault) = self.check(cx) {
                (self.ctl0, self.ctl1) = old;
                return Err(fault);
            }
            self.release(cx)?;
        } else if old.1 & ctl1::UCSWRST == 0 && low & ctl1::UCSWRST != 0 {
            self.hold(cx);
        }
        if !self.enabled() && self.i2c_mode() {
            self.i2c_reset();
        }
        Ok(())
    }

    fn statw_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.i2c_mode() {
            return Err(PeripheralFault::Undefined {
                what: "a write to UCBxSTATW in I2C mode, which SLAU445I table 24-3 makes \
                       read-only",
            });
        }
        if self.enabled() && (self.stat ^ value) & stat::UCLISTEN != 0 {
            return Err(CONFIGURING);
        }
        self.stat = value & STAT;
        Ok(())
    }

    /// A write to UCBxTXBUF. One that a 4-pin master's UCxSTE holds
    /// inactive is undefined, SLAZ664S USCI50.
    fn txbuf_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
        if self.master() && self.stopped(cx, self.mode) {
            return Err(self.stopped_fault(
                "eUSCI_B turning on SMCLK, which a low-power mode stops, to transmit",
            ));
        }
        if self.i2c_mode() {
            self.txbuf = value;
            return self.with_i2c(cx, I2c::txbuf_write);
        }
        if self.on_modclk() {
            cx.report(Finding::erratum(cx.time(), USCI45));
        }
        // "The MSB of UCxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.ctl0 & ctl0::UC7BIT != 0 { value & 0x7F } else { value };
        self.with_spi(cx, Spi::txbuf_write);
        Ok(())
    }

    /// A read of UCBxRXBUF.
    fn rxbuf_read(&mut self, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        if !self.enabled() {
            return Ok(self.rxbuf);
        }
        if !self.i2c_mode() {
            return Ok(self.with_spi(cx, Spi::rxbuf_read));
        }
        let (value, wake) = self.with_i2c(cx, I2c::rxbuf_read)?;
        if wake {
            cx.wake();
        }
        Ok(value)
    }

    /// A write of UCBxIE, whose enable of a flag with no defined value
    /// faults.
    fn ie_write(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let mask = if self.i2c_mode() { I2C_FLAGS } else { RX | TX };
        let value = value & mask;
        if value & !self.ie & self.undefined != 0 {
            return Err(PeripheralFault::Undefined {
                what: "an interrupt enable of an eUSCI_B flag that holds no defined value",
            });
        }
        self.ie = value;
        Ok(())
    }

    /// A write of a register that may only change in reset, which holds
    /// `old`, with `value`.
    fn configure(&self, old: u16, value: u16) -> Result<u16, PeripheralFault> {
        match self.enabled() && value != old {
            true => Err(CONFIGURING),
            false => Ok(value),
        }
    }

    /// The register at `addr`, if the access may be made.
    fn register(&self, addr: u32, size: Size) -> Result<(u32, Register), PeripheralFault> {
        let found = self.registers.iter().find(|&&(at, _)| at == addr & !1);
        let Some(&(at, register)) = found else {
            return Err(PeripheralFault::BadDataAddress { addr });
        };
        if size != Size::Half && !register.bytes() {
            return Err(PeripheralFault::Undefined {
                what: "a byte access to a register of eUSCI_B that SLAU445I tables 23-11 and \
                       24-3 give as a word",
            });
        }
        Ok((addr - at, register))
    }

    /// What UCBxSTATW reads: in I2C mode the byte counter and the bus's
    /// state.
    fn statw(&self) -> u16 {
        match self.i2c_mode() {
            true => {
                let low = self.stat | self.i2c.status();
                u16::from(self.i2c.byte_count()) << 8 | u16::from(low)
            }
            false => u16::from(self.stat | u8::from(self.spi.busy())),
        }
    }

    /// What UCBxIFG reads. One with a flag that holds no defined value is a
    /// finding.
    fn ifg_read(&self, cx: &mut BusCx) -> u16 {
        if !self.i2c_mode() {
            return self.ifg & (RX | TX);
        }
        if self.undefined != 0 {
            cx.report(Finding::undefined_register(cx.time(), "UCBxIFG"));
        }
        self.ifg
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (offset, register) = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = match register {
            Register::Ctlw0 => u16::from(self.ctl0) << 8 | u16::from(self.ctl1),
            Register::Ctlw1 => self.ctlw1,
            Register::Brw => self.brw,
            Register::Statw => self.statw(),
            Register::Tbcnt => u16::from(self.tbcnt),
            Register::Rxbuf => u16::from(self.rxbuf_read(cx)?),
            Register::Txbuf => u16::from(self.txbuf),
            Register::I2coa(x) => self.i2coa[x],
            Register::Addrx => self.addrx,
            Register::Addmask => self.addmask,
            Register::I2csa => self.i2csa,
            Register::Ie => self.ie,
            Register::Ifg => self.ifg_read(cx),
            Register::Iv => self.iv_take(),
        };
        Ok(lane_read(value, offset, size))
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
        let value = lane_write(old, offset, size, value);
        match register {
            Register::Ctlw0 => self.ctlw0_write(value, cx)?,
            Register::Ctlw1 => self.ctlw1 = self.configure(self.ctlw1, value & ctlw1::BITS)?,
            Register::Brw => self.brw = self.configure(self.brw, value)?,
            Register::Statw => self.statw_write(value as u8)?,
            Register::Tbcnt => {
                self.tbcnt = self.configure(self.tbcnt.into(), value & 0xFF)? as u8;
            }
            Register::Rxbuf | Register::Addrx => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to UCBxRXBUF or UCBxADDRX, which SLAU445I tables 23-11 and \
                           24-3 make read-only",
                });
            }
            Register::Txbuf => self.txbuf_write(value as u8, cx)?,
            Register::I2coa(x) => {
                let bits = if x == 0 { 0x87FF } else { 0x07FF };
                self.i2coa[x] = self.configure(self.i2coa[x], value & bits)?;
            }
            Register::Addmask => self.addmask = self.configure(self.addmask, value & 0x3FF)?,
            Register::I2csa => self.i2csa = value & 0x3FF,
            Register::Ie => self.ie_write(value)?,
            Register::Ifg if self.i2c_mode() => {
                let mut ifg = value & I2C_FLAGS;
                if self.ifg & !ifg & flags::AL != 0 {
                    ifg &= !flags::TX;
                }
                (self.ifg, self.undefined) = (ifg, 0);
            }
            Register::Ifg => self.ifg = value & (RX | TX),
            Register::Iv if self.i2c_mode() => self.flags_clear(self.ifg & self.ie),
            Register::Iv => _ = self.iv_take(),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// SMCLK changed, or whether it runs, [`CLOCK_CHANGED`]: work the master
    /// out up to now, and go on with the new SMCLK, unless it transfers. In I2C
    /// mode the new SCL must not be above fSCL.
    fn signal(&mut self, signal: Told, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal != CLOCK_CHANGED || !self.enabled() || !self.master() || self.on_modclk() {
            return Ok(());
        }
        self.catch_up(cx)?;
        let clock = Some(cx.shared::<Shared>().clocks.get(Line::Smclk));
        if self.needs_clock()
            && (clock.map(Counted::Line) != self.clock || Regs::halted(cx, self.mode))
        {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of SMCLK, or of whether it runs, while an eUSCI_B master \
                       transfers",
            });
        }
        if self.i2c_mode() {
            self.i2c_view(|i2c, regs| i2c.check::<Shared>(regs, clock, cx))?;
        }
        self.clock = clock.map(Counted::Line);
        self.spi.retime(clock, true);
        self.i2c.retime(self.clock, true);
        Ok(())
    }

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
        if self.needs_clock() && self.stopped(cx, mode) {
            return Err(self.stopped_fault(
                "eUSCI_B keeping SMCLK on, which a low-power mode stops with SMCLKREQEN clear, \
                 while it is busy",
            ));
        }
        if mode & SCG1 != 0 && self.mode & SCG1 == 0 {
            self.i2c.modclk_stops();
        }
        self.mode = mode;
        Ok(true)
    }
}
