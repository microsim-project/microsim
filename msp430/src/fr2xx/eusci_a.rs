//! The enhanced universal serial communication interface A, eUSCI_A, in UART
//! mode, SLAU445I chapter 22, and in SPI mode, UCSYNC set, chapter 23. Also
//! SLASE59F section 6.10.8.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which hand the UART mode to [`crate::uart`] and the
//! SPI mode to [`crate::spi`] with the registers they use. Their bits are
//! where USCI_A's are: UCAxCTLW0's high byte is UCAxCTL0, its low byte
//! UCAxCTL1, and UCAxSTATW's low byte UCAxSTAT.
//!
//! # Clock
//!
//! UCSSELx selects BRCLK: 10b and 11b select SMCLK, 01b MODCLK, which runs
//! at fMODOSC, SLASE59F table 6-7, and 00b UCLK in UART mode, the rising edges
//! at UCAxCLK while its port gives the pin to the module, of a clock or of
//! pulses that the board drives there (see [`crate::pin_clock::Rises`]). A
//! UCLK above feUSCI, 16 MHz in table 5-14, is a finding, as is a pulse
//! shorter than such a clock's, or a bit that UCLK's pulses make shorter than
//! fBITCLK allows. No low-power mode stops it. The module counts a clock in a
//! clock domain of its own, so TXD changes at its edges, whatever MCLK, and
//! at the rises of pulses, between MCLK's edges. A character
//! that the UART sends or receives on SMCLK from the DCO before the FLL has
//! locked is a finding, as its time is not known: see [`crate::fr2xx::cs`].
//! In a low-power mode the module requests SMCLK while it is busy, SLAU445I
//! section 22.3.14, which SMCLKREQEN grants, section 3.2.12. MODCLK is off in
//! LPM3 and LPM4, SLASE59F table 6-1, and MODOSCREQEN, which would grant the
//! request, has no model: the module on MODCLK busy in them is undefined.
//!
//! UCSWRST holds the module in reset, set by a PUC, and a set of it sets
//! UCTXIFG and clears UCRXIE, UCTXIE, UCRXIFG, UCRXERR, UCBRK, UCPE, UCOE,
//! UCFE, UCSTOE and UCBTOE, section 22.3.1. It leaves UCSTTIFG, UCTXCPTIFG
//! and their enables, which the section does not name. TXD, on a net of its
//! own named like `eUSCI_A0.TXD`, which the port drives the pin from, is a
//! level nobody knows in reset.
//!
//! # Deglitch
//!
//! UCGLITx selects the receive deglitch time tt. The documents disagree:
//! SLASE59F table 5-15 has 12, 40, 68 and 110 ns, typical, and SLAU445I table
//! 22-9 "Approximately" 2, 50, 100 and 200 ns. The model takes the data
//! sheet's, which the user's guide refers to. As it gives no limits, any low
//! pulse shorter than tt may or may not start a character, and is a finding.
//!
//! # SPI mode
//!
//! A master counts SMCLK as the UART does, and a slave the clock that its
//! master gives it. A master on MODCLK, which is asynchronous to MCLK, may
//! stretch the high phase of the first bit, SLAZ664S USCI45: each character
//! it starts is a finding. UCSWRST resets UCRXIE, UCTXIE, UCRXIFG, UCOE and
//! UCFE and sets UCTXIFG, section 23.3.1. UCAxMCTLW should be cleared, section
//! 23.3.6, and a master's UCSSELx = 00b is reserved: both are undefined. So are
//! the cases of SLAZ664S USCI47 and USCI50, see [`crate::fr2xx::eusci_b`].
//! UCSTEM, the slave enable that a 4-pin master drives, has no model and
//! faults.
//!
//! # Interrupts
//!
//! UCAxIFG's flags request the module's one interrupt with their enables in
//! UCAxIE. UCAxIV gives the enabled flag first in priority: UCRXIFG 02h,
//! UCTXIFG 04h, UCSTTIFG 06h and UCTXCPTIFG 08h. A read of it clears that
//! flag. In UART mode a write clears all that are enabled, section
//! 22.3.15.4, and in SPI mode only the first, section 23.3.8.3.
//!
//! # Access
//!
//! The registers are words. Byte accesses reach UCAxCTLW0, UCAxBRW and
//! UCAxIRCTL, which table 22-7 names by their bytes too: a byte access to
//! another register faults.
//!
//! # Not modelled
//!
//! A fault: the multiprocessor formats and UCDORM, UCTXADDR,
//! automatic baud rate detection, and the IrDA encoder and decoder. So is a
//! change of SMCLK, or of whether it runs, while a character is sent or
//! received, which SLAU445I does not cover. Between characters the module goes
//! on with the new SMCLK, which the clock system signals: see
//! [`crate::bcs::CLOCK_CHANGED`].
//!
//! What SLAU445I leaves unsettled faults too: a change of the configuration
//! while UCSWRST is clear, which section 22.3.1 says to make with it set, a
//! write to UCAxTXBUF in reset, a break of a character other than 0, a clear
//! of UCOE by software, after which it "does not function correctly", a UCBRx
//! below 3 in low-frequency mode, which may give at most a third of BRCLK, a
//! UCBRx of 0 in oversampling mode, and a BITCLK above SLASE59F table 5-14's 5
//! MHz. So does clearing UCSWRST after UCRXIE, UCTXIE, UCRXIFG or UCTXIFG were
//! written while it held them reset.

// TODO: measure on an MSP430FR2433 how many cycles of BRCLK after a write to
// UCAxTXBUF the start bit begins, when UCRXIFG and UCSTTIFG are set, the
// synchronisation of the start edge to BRCLK, what TXD is while UCSWRST is
// set, and what setting UCSWRST does to UCSTTIFG and UCTXCPTIFG. The model has
// the start bit at the next edge of BRCLK, UCRXIFG at the stop bit's last
// sample, UCSTTIFG at the start bit's, the start edge at the next edge of
// BRCLK, TXD unknown in reset, and the two flags left alone.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal as Told, Size};
use microsim_core::sim::net::{Drive, DriverId, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Peripheral as Description};

use super::cs::Line;
use super::eusci_b::USCI45;
use super::sys::Shared;
use super::{lane_read, lane_write};
use crate::bcs::{self, CLOCK_CHANGED, Counting, Tick};
use crate::pin_clock::{Counted, Limit, Rises};
use crate::port::{Pin, Pins, Shared as _};
use crate::spi::{self, Drivers, Family, Registers as SpiRegisters, Signal, Signals, Spi};
use crate::timer_a::Shared as _;
use crate::uart::{Generator, Registers as UartRegisters, Uart, ctl0, ctl1, flags, stat};

/// UCAxMCTLW's bits. SLAU445I section 22.4.4.
pub mod mctlw {
    pub const UCBRS: u16 = 0xFF00;
    pub const UCBRF: u16 = 0x00F0;
    pub const UCOS16: u16 = 0x0001;
}

/// UCAxCTLW0's UCSTEM in SPI mode, in its low byte. SLAU445I section 23.4.1.
const UCSTEM: u8 = 0x02;
/// UCAxCTLW0's low bits that SPI mode reserves.
const SPI_RESERVED: u8 = 0x3C;
/// UCAxSTATW's bits in SPI mode. SLAU445I section 23.4.3.
const SPI_STAT: u8 = spi::stat::UCLISTEN | spi::stat::UCFE | spi::stat::UCOE;

/// UCAxCTLW1's UCGLITx. SLAU445I section 22.4.2.
const UCGLIT: u16 = 0x0003;
/// UCAxABCTL's UCABDEN. SLAU445I section 22.4.8.
const UCABDEN: u16 = 0x0001;
/// UCAxABCTL's UCSTOE and UCBTOE.
const TIMEOUTS: u16 = 0x000C;
/// UCAxABCTL's bits that hold what is written.
const ABCTL: u16 = 0x003D;
/// UCAxIRCTL's UCIREN. SLAU445I section 22.4.9.
const UCIREN: u16 = 0x0001;
/// The flags of UCAxIFG and the enables of UCAxIE. SLAU445I sections 22.4.10
/// and 22.4.11.
const FLAGS: u16 = 0x000F;

/// tt for each UCGLITx, typical. SLASE59F table 5-15.
const DEGLITCH: [Time; 4] =
    [Time::from_ns(12), Time::from_ns(40), Time::from_ns(68), Time::from_ns(110)];

/// What a change of the configuration while UCSWRST is clear faults with.
const CONFIGURING: PeripheralFault = PeripheralFault::Undefined {
    what: "a change of eUSCI_A's configuration while UCSWRST is clear, which SLAU445I section \
           22.3.1 says to make with it set",
};

/// What a finding of the module names as having noticed it.
const BY: &str = "eUSCI_A";
/// What names UCLK in a finding.
const BY_UCLK: &str = "eUSCI_A's UCLK";

/// SCG1 in the low-power mode, SR's bits 7:4 shifted down, which stops
/// MODCLK in LPM3 and LPM4, SLASE59F table 6-1.
const SCG1: u32 = 0b1000;

/// A register of eUSCI_A in UART mode, by its offset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Ctlw0,
    Ctlw1,
    Brw,
    Mctlw,
    Statw,
    Rxbuf,
    Txbuf,
    Abctl,
    Irctl,
    Ie,
    Ifg,
    Iv,
}

impl Register {
    /// The register that the description names `name`, of eUSCI_A `n`, such
    /// as UCA0CTLW0.
    fn named(n: &str, name: &str) -> Option<Register> {
        Some(match name.strip_prefix("UCA")?.strip_prefix(n)? {
            "CTLW0" => Register::Ctlw0,
            "CTLW1" => Register::Ctlw1,
            "BRW" => Register::Brw,
            "MCTLW" => Register::Mctlw,
            "STATW" => Register::Statw,
            "RXBUF" => Register::Rxbuf,
            "TXBUF" => Register::Txbuf,
            "ABCTL" => Register::Abctl,
            "IRCTL" => Register::Irctl,
            "IE" => Register::Ie,
            "IFG" => Register::Ifg,
            "IV" => Register::Iv,
            _ => return None,
        })
    }

    /// Whether table 22-7 names the register by its bytes too.
    fn bytes(self) -> bool {
        matches!(self, Register::Ctlw0 | Register::Brw | Register::Irctl)
    }
}

#[derive(Clone, Debug)]
pub struct Regs {
    /// The module's name, like eUSCI_A0, as it uses a clock and its pins.
    name: String,
    /// Each register's address.
    registers: Vec<(u32, Register)>,
    /// The vector of its interrupt.
    vector: u32,
    /// UCAxCTL0, UCAxCTLW0's high byte.
    ctl0: u8,
    /// UCAxCTL1, UCAxCTLW0's low byte.
    ctl1: u8,
    ctlw1: u16,
    /// UCBRx.
    brw: u16,
    mctlw: u16,
    /// UCAxSTATW, without UCBUSY.
    stat: u8,
    rxbuf: u8,
    txbuf: u8,
    abctl: u16,
    irctl: u16,
    ie: u8,
    ifg: u8,
    /// BRCLK, while UCSWRST is clear.
    clock: Option<Counted>,
    /// The time up to which what UCAxCLK reads is checked, while the UART
    /// counts it.
    uclk_seen: Time,
    /// The low-power mode, SR's bits 7:4 shifted down, while the core
    /// sleeps.
    mode: u32,
    /// The module's clock domain.
    counting: Counting,
    /// UCAxCLK, which UCLK comes from, and the fastest clock it may carry.
    uclk: (Signal, Limit),
    /// UART mode, UCSYNC clear.
    uart: Uart,
    /// SPI mode, UCSYNC set.
    spi: Spi,
}

pub type EusciA = Async<Regs>;

/// eUSCI_A `description` of `device`, which reads its inputs from the pins
/// in `pins`, drives TXD on `txd` with `driver`, and its SPI outputs with
/// `drivers`. UCLK may run up to `limit`.
pub fn new(
    device: &Chip,
    description: &Description,
    pins: &Pins,
    (txd, driver): (NetId, DriverId),
    (drivers, limit): (Drivers, Limit),
) -> Result<EusciA, String> {
    let name = &description.name;
    let Some(n) = description.n.as_deref() else {
        return Err(format!("{name} has no number"));
    };
    let mut registers = Vec::new();
    for register in &description.registers {
        let Some(which) = Register::named(n, &register.name) else {
            return Err(format!("{name} has a register {} that eUSCI_A has not", register.name));
        };
        registers.push((register.address, which));
    }
    let vector = description.interrupts.iter().find(|i| i.name == "global");
    let Some(vector) = vector.map(|i| i.number) else {
        return Err(format!("{name} has no interrupt global"));
    };
    let rxd = Signal::of(device, name, "RXD", pins).pin;
    let regs = Regs {
        name: name.clone(),
        registers,
        vector,
        ctl0: 0,
        ctl1: ctl1::UCSWRST,
        ctlw1: UCGLIT,
        brw: 0,
        mctlw: 0,
        stat: 0,
        rxbuf: 0,
        txbuf: 0,
        abctl: 0,
        irctl: 0,
        ie: 0,
        ifg: flags::TX,
        clock: None,
        uclk_seen: Time::ZERO,
        mode: 0,
        counting: Counting::default(),
        uclk: (Signal::of(device, name, "CLK", pins), limit),
        uart: Uart::new(name, rxd, txd),
        spi: Spi::new(Signals::of(device, name, pins), false),
    };
    // The function runs at a change of UCAxCLK between the chip's edges, for
    // a bit that starts at a rise of UCLK while it carries pulses.
    Ok(Async::new(regs, move |cx| behaviour(cx, driver, drivers)).between_edges())
}

/// Keep the registers worked out and drive the outputs: again after a write,
/// after the core sleeps or wakes, after its clock changes, at the next thing
/// that happens, and at a change of an input.
async fn behaviour(cx: Cx<Regs>, driver: DriverId, drivers: Drivers) {
    let (mut driven, mut spi_driven) = (None, None);
    let mut pulses = false;
    loop {
        // Only the UART on UCLK's pulses runs between the chip's edges.
        if !pulses && cx.early() {
            cx.edge().await;
        }
        let (wake, drive, outputs, inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            regs.uclk_check(bus);
            regs.counting.follow(regs.clock.and_then(|clock| clock.tick(bus.nets)), bus);
            pulses = regs.on_pulses();
            let uart = regs.uart_view(|uart, uart_regs| uart.next(uart_regs, bus));
            let spi = regs.spi_view(|spi, spi_regs| spi.next(spi_regs, bus));
            let next = [uart, spi].into_iter().flatten().min();
            let mut inputs: Vec<NetId> = regs.uart_view(Uart::rx_net).into_iter().collect();
            inputs.extend(regs.spi_view(Spi::watched));
            let outputs = regs.spi_view(Spi::outputs);
            let uclk = regs.uclk_pin().map(|pin| pin.net);
            let wake = next.map(|time| bus.clock.edge_at_or_after(time));
            (wake, regs.drive(), outputs, (inputs, uclk))
        });
        let (inputs, uclk) = inputs;
        if driven != Some(drive) {
            driven = Some(drive);
            match pulses {
                true => cx.pass_on(driver, drive),
                false => cx.drive(driver, drive),
            }
        }
        drivers.drive(outputs, &mut spi_driven, |driver, drive| cx.drive(driver, drive));
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        // Between the chip's edges, a step before the next edge waits for it.
        let waits = waits.chain(wake.map(|cycle| match cycle <= cx.now() {
            true => cx.edge(),
            false => cx.until(cycle),
        }));
        let waits = waits.chain(uclk.map(|net| cx.wave_changed(net)));
        first(waits.chain(inputs.into_iter().map(|net| cx.changed(net)))).await;
    }
}

impl Regs {
    fn enabled(&self) -> bool {
        self.ctl1 & ctl1::UCSWRST == 0
    }

    /// Whether UCSYNC selects SPI mode.
    fn sync(&self) -> bool {
        self.ctl0 & ctl0::UCSYNC != 0
    }

    fn master(&self) -> bool {
        self.ctl0 & spi::ctl0::UCMST != 0
    }

    /// Whether the module is busy: the UART has a character, or the SPI
    /// master one to shift.
    fn busy(&self) -> bool {
        self.uart.busy() || self.spi.busy()
    }

    /// SMCLK is stopped by the low-power mode `mode`.
    fn halted(cx: &BusCx, mode: u32) -> bool {
        cx.shared::<Shared>().stops(bcs::Line::Smclk, mode)
    }

    /// Whether BRCLK is MODCLK: the UART or an SPI master with UCSSELx = 01b,
    /// SLASE59F table 6-7.
    fn on_modclk(&self) -> bool {
        self.counts() && self.ctl1 & ctl1::UCSSEL == ctl1::UCSSEL_ACLK
    }

    /// Whether BRCLK is UCLK: the UART with UCSSELx = 00b, SLAU445I table
    /// 22-8.
    fn on_uclk(&self) -> bool {
        !self.sync() && self.ctl1 & ctl1::UCSSEL == 0
    }

    /// BRCLK is stopped by the low-power mode `mode`: SMCLK as the clock
    /// system has it, MODCLK in LPM3 and LPM4, and UCLK in none.
    fn stopped(&self, cx: &BusCx, mode: u32) -> bool {
        match () {
            _ if self.on_modclk() => mode & SCG1 != 0,
            _ if self.on_uclk() => false,
            _ => Regs::halted(cx, mode),
        }
    }

    /// What the module that needs BRCLK while the low-power mode stops it
    /// faults with.
    fn stopped_fault(&self, what: &'static str) -> PeripheralFault {
        match self.on_modclk() {
            true => PeripheralFault::Undefined {
                what: "eUSCI_A on MODCLK busy in LPM3 or LPM4, which SLASE59F table 6-1 has \
                       MODCLK off in",
            },
            false => PeripheralFault::Unmodelled { what },
        }
    }

    /// BRCLK, and the line of the clock system it is on: MODCLK, which is on
    /// none, or SMCLK.
    fn brclk(&self, cx: &BusCx) -> (Tick, Option<Line>) {
        let clocks = &cx.shared::<Shared>().clocks;
        match self.on_modclk() {
            true => (clocks.modclk, None),
            false => (clocks.get(Line::Smclk), Some(Line::Smclk)),
        }
    }

    /// UCLK, the rises at UCAxCLK, which its port has to give the module, and
    /// a finding of what it reads now.
    fn uclk(&self, cx: &BusCx) -> Result<(Rises, Option<Finding<()>>), PeripheralFault> {
        let (Signal { name, pin }, limit) = &self.uclk;
        let Some(pin) = *pin else {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_A counting UCLK, which no pin of the package carries",
            });
        };
        if !cx.shared::<Shared>().inputs().contains(name) {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_A counting UCLK at a pin that its port does not give to eUSCI_A",
            });
        }
        let rises = Rises(pin);
        Ok((rises, rises.check_at(cx.nets, limit, (cx.time(), BY_UCLK))))
    }

    /// The pin of UCLK, while the UART counts it.
    fn uclk_pin(&self) -> Option<Pin> {
        self.uclk.0.pin.filter(|_| self.enabled() && self.on_uclk())
    }

    /// Report what is wrong with what UCAxCLK has read since it was last
    /// looked at, while the UART counts it.
    fn uclk_check(&mut self, cx: &mut BusCx) {
        let Some(pin) = self.uclk_pin() else { return };
        let (from, to) = (self.uclk_seen, self.now(cx));
        if to <= from {
            return;
        }
        for finding in Rises(pin).check(cx.nets, &self.uclk.1, (from, to), BY_UCLK) {
            cx.report(finding);
        }
        self.uclk_seen = to;
    }

    /// Whether the UART counts UCLK while it carries pulses, between the
    /// chip's edges.
    fn on_pulses(&self) -> bool {
        self.uclk_pin().is_some() && self.counting.on_chip_clock()
    }

    /// The time up to which to work the module out: the moment being
    /// processed while the UART counts UCLK's pulses, as the function runs
    /// between the chip's edges, and the edge otherwise.
    fn now(&self, cx: &BusCx) -> Time {
        if self.on_pulses() { cx.moment() } else { cx.time() }
    }

    /// The registers that the UART uses, with `ctl1`, `stat`, `rxbuf` and
    /// `flags` as it may change them.
    fn uart_registers<'a>(
        &self,
        (ctl1, stat, rxbuf, flags): (&'a mut u8, &'a mut u8, &'a mut u8, &'a mut u8),
        halted: bool,
    ) -> UartRegisters<'a> {
        UartRegisters {
            ctl0: self.ctl0,
            ctl1,
            br: self.brw,
            // "UCBRSx ... bit 0 (Start Bit)" is its MSB, table 22-2.
            brs: (((self.mctlw & mctlw::UCBRS) >> 8) as u8).reverse_bits(),
            brf: ((self.mctlw & mctlw::UCBRF) >> 4) as u8,
            os16: self.mctlw & mctlw::UCOS16 != 0,
            generator: Generator::Eusci,
            stat,
            rxbuf,
            txbuf: self.txbuf,
            flags,
            deglitch: (Time::ZERO, DEGLITCH[usize::from(self.ctlw1 & UCGLIT)]),
            halted,
        }
    }

    /// `f` with the UART, the registers it uses, and `cx`.
    fn with_uart<T>(
        &mut self,
        cx: &mut BusCx,
        f: impl FnOnce(&mut Uart, &mut UartRegisters, &mut BusCx) -> T,
    ) -> T {
        let halted = self.stopped(cx, self.mode);
        let (mut ctl1, mut stat, mut rxbuf, mut ifg) = (self.ctl1, self.stat, self.rxbuf, self.ifg);
        let mut regs = self.uart_registers((&mut ctl1, &mut stat, &mut rxbuf, &mut ifg), halted);
        let value = f(&mut self.uart, &mut regs, cx);
        (self.ctl1, self.stat, self.rxbuf, self.ifg) = (ctl1, stat, rxbuf, ifg);
        value
    }

    /// `f` with the SPI, the registers it uses, and `cx`.
    fn with_spi<T>(
        &mut self,
        cx: &mut BusCx,
        f: impl FnOnce(&mut Spi, &mut SpiRegisters, &mut BusCx) -> T,
    ) -> T {
        let halted = self.master() && self.stopped(cx, self.mode);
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

    /// `f` with the UART and a copy of the registers it uses.
    fn uart_view<T>(&self, f: impl FnOnce(&Uart, &UartRegisters) -> T) -> T {
        let (mut ctl1, mut stat, mut rxbuf, mut ifg) = (self.ctl1, self.stat, self.rxbuf, self.ifg);
        let regs = self.uart_registers((&mut ctl1, &mut stat, &mut rxbuf, &mut ifg), false);
        f(&self.uart, &regs)
    }

    /// The level that TXD is driven with: unknown in reset, none in SPI mode,
    /// and the UART's otherwise.
    fn drive(&self) -> Drive {
        match () {
            _ if !self.enabled() => Drive::Unknown,
            _ if self.sync() => Drive::HighZ,
            _ => self.uart.drive(),
        }
    }

    /// Work the module out up to [`Regs::now`]. A character under way on
    /// SMCLK whose frequency is not known is a finding. MODCLK's is known.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Ok(());
        }
        let to = self.now(cx);
        match self.sync() {
            true => self.with_spi(cx, Spi::catch_up::<Shared>)?,
            false => self.with_uart(cx, |uart, regs, cx| uart.catch_up::<Shared>(regs, cx, to))?,
        }
        let counting = self.uart.busy() || self.spi_view(Spi::needs_clock);
        let known = self.on_modclk()
            || self.on_uclk()
            || cx.shared::<Shared>().clocks.known_at(Line::Smclk, cx.time());
        if counting && !known {
            cx.report(Finding::unknown_frequency(cx.time(), BY));
        }
        Ok(())
    }

    // ---- interrupts ----

    /// The bits of UCAxIFG and UCAxIE: four in UART mode, and UCRXIFG and
    /// UCTXIFG in SPI mode. SLAU445I sections 22.4.11 and 23.4.7.
    fn flags(&self) -> u16 {
        if self.sync() { 0x0003 } else { FLAGS }
    }

    /// What UCAxIV reads: the enabled flag first in priority, as twice its
    /// bit's number and 2, or 0. SLAU445I section 22.4.12.
    fn iv(&self) -> u16 {
        let pending = self.ifg & self.ie;
        match pending {
            0 => 0,
            _ => 2 * pending.trailing_zeros() as u16 + 2,
        }
    }

    // ---- configuration ----

    /// Hold the module in reset, as setting UCSWRST does. Section 22.3.1.
    fn hold(&mut self, cx: &mut BusCx) {
        self.clock = None;
        self.uart.stop();
        self.spi.stop();
        self.stat &= !(stat::UCRXERR | stat::UCBRK | stat::UCPE | stat::UCOE | stat::UCFE);
        self.abctl &= !TIMEOUTS;
        self.ie &= !(flags::RX | flags::TX);
        self.ifg = self.ifg & !flags::RX | flags::TX;
        cx.shared_mut::<Shared>().clocks.count(&self.name, None);
    }

    /// Check what the registers set up, as UCSWRST is cleared.
    fn check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let both = flags::RX | flags::TX;
        if self.ie & both != 0 || self.ifg & both != flags::TX {
            return Err(PeripheralFault::Undefined {
                what: "clearing UCSWRST after eUSCI_A's UCRXIE, UCTXIE, UCRXIFG or UCTXIFG were \
                       written while it held them reset, which SLAU445I section 22.3.1 does not \
                       settle",
            });
        }
        if self.sync() {
            return self.spi_check(cx);
        }
        if self.ctl0 & ctl0::UCMODE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_A's multiprocessor formats and automatic baud rate detection, \
                       UCMODEx not 0",
            });
        }
        let oversampling = self.mctlw & mctlw::UCOS16 != 0;
        if !oversampling && self.brw < 3 {
            return Err(PeripheralFault::Undefined {
                what: "a UCBRx below 3 in low-frequency mode, where SLAU445I section 22.3.9.1 \
                       gives at most a third of BRCLK",
            });
        }
        if oversampling && self.brw == 0 {
            return Err(PeripheralFault::Undefined {
                what: "a UCBRx of 0 in oversampling mode, which SLAU445I section 22.3.11.2 \
                       multiplies by 16",
            });
        }
        // UCLK's pulses are checked bit by bit, by the UART.
        let hz = match self.on_uclk() {
            true => Counted::Pin(self.uclk(cx)?.0).tick(cx.nets).map(|tick| tick.hz),
            false => Some(self.brclk(cx).0.hz),
        };
        let bitclk = hz.map(|hz| hz / u64::from(self.brw) / if oversampling { 16 } else { 1 });
        if bitclk.is_some_and(|bitclk| bitclk > Generator::Eusci.bitclk_max()) {
            return Err(PeripheralFault::Undefined {
                what: "a BITCLK above fBITCLK, 5 MHz in SLASE59F table 5-14",
            });
        }
        Ok(())
    }

    /// Check what the registers set up for SPI mode, as UCSWRST is cleared.
    fn spi_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let mode = self.ctl0 & spi::ctl0::UCMODE;
        if mode == spi::ctl0::UCMODE {
            return Err(PeripheralFault::Undefined {
                what: "UCMODEx = 11b with UCSYNC set, I2C mode, which eUSCI_A has not",
            });
        }
        if self.mctlw != 0 {
            return Err(PeripheralFault::Undefined {
                what: "UCAxMCTLW set in SPI mode, where SLAU445I section 23.3.6 says it should be \
                       cleared",
            });
        }
        if self.master() {
            if self.ctl1 & ctl1::UCSSEL == 0 {
                return Err(PeripheralFault::Undefined {
                    what: "an SPI master with UCSSELx = 00b, which SLAU445I table 23-3 reserves",
                });
            }
            if mode != 0 && self.ctl1 & UCSTEM != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "UCSTEM, the slave enable that a 4-pin SPI master drives on UCxSTE",
                });
            }
        } else if self.ctl0 & spi::ctl0::UCCKPH != 0 {
            let idle = self.ctl0 & spi::ctl0::UCCKPL != 0;
            if self.spi.clk(cx) != Some(idle) {
                return Err(PeripheralFault::Undefined {
                    what: "clearing UCSWRST of an SPI slave with UCCKPH set while UCxCLK is not \
                           at its idle level, after which SLAZ664S USCI47 says it sends and \
                           receives wrongly",
                });
            }
        }
        self.spi_view(|_, regs| Spi::check(regs))
    }

    /// Whether the module counts BRCLK, which an SPI slave does not.
    fn counts(&self) -> bool {
        !self.sync() || self.master()
    }

    /// The address at which the clock system signals a change of SMCLK: the
    /// first register's.
    fn base(&self) -> u32 {
        self.registers.first().map_or(0, |&(addr, _)| addr)
    }

    /// Release the module from reset, as clearing UCSWRST does, and have the
    /// clock system keep BRCLK, which an SPI slave has not, and signal a
    /// change of it.
    fn release(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (counts, base) = (self.counts(), self.base());
        let (brclk, line) = match self.on_uclk() {
            true => {
                let (rises, finding) = self.uclk(cx)?;
                if let Some(finding) = finding {
                    cx.report(finding);
                }
                self.uclk_seen = cx.time();
                (Counted::Pin(rises), None)
            }
            false => {
                let (tick, line) = self.brclk(cx);
                (Counted::Line(tick), line)
            }
        };
        self.clock = counts.then_some(brclk);
        let line = line.filter(|_| counts);
        cx.shared_mut::<Shared>().clocks.follow(&self.name, line, base);
        let clock = self.clock;
        match self.sync() {
            true => {
                let tick = clock.and_then(Counted::line);
                self.with_spi(cx, |spi, regs, cx| spi.start(regs, tick, cx));
            }
            false => self.uart.start(clock, cx.time()),
        }
        Ok(())
    }

    /// A write of `value` to a register that may only change in reset,
    /// which holds `old`.
    fn configure(&self, old: u16, value: u16) -> Result<u16, PeripheralFault> {
        match self.enabled() && value != old {
            true => Err(CONFIGURING),
            false => Ok(value),
        }
    }

    fn ctlw0_write(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (high, mut low) = ((value >> 8) as u8, value as u8);
        let sync = high & ctl0::UCSYNC != 0;
        if sync {
            low &= !SPI_RESERVED;
        }
        if !sync && low & ctl1::UCDORM != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "UCDORM, the dormant mode of eUSCI_A's multiprocessor formats",
            });
        }
        if !sync && low & ctl1::UCTXADDR != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "UCTXADDR, the address of eUSCI_A's multiprocessor formats",
            });
        }
        let releasing = !self.enabled() && low & ctl1::UCSWRST == 0;
        let staying = self.enabled() && low & ctl1::UCSWRST == 0;
        let frozen = ctl1::UCSSEL | if sync { UCSTEM } else { 0 };
        if staying && (high != self.ctl0 || (self.ctl1 ^ low) & frozen != 0) {
            return Err(CONFIGURING);
        }
        let old = (self.ctl0, self.ctl1);
        (self.ctl0, self.ctl1) = (high, low);
        if releasing {
            if let Err(fault) = self.check(cx) {
                (self.ctl0, self.ctl1) = old;
                return Err(fault);
            }
            self.release(cx)?;
        } else if old.1 & ctl1::UCSWRST == 0 && low & ctl1::UCSWRST != 0 {
            self.hold(cx);
        }
        Ok(())
    }

    fn statw_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.enabled() && (self.stat ^ value) & stat::UCLISTEN != 0 {
            return Err(CONFIGURING);
        }
        if self.stat & !value & stat::UCOE != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a clear of UCOE by software, after which SLAU445I section 22.4.5 says it \
                       does not function correctly",
            });
        }
        self.stat = value & if self.sync() { SPI_STAT } else { !stat::UCBUSY };
        Ok(())
    }

    fn txbuf_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Err(PeripheralFault::Undefined {
                what: "a write to UCAxTXBUF while UCSWRST holds eUSCI_A in reset",
            });
        }
        if self.sync() {
            return self.spi_txbuf_write(value, cx);
        }
        if self.ctl1 & ctl1::UCTXBRK != 0 && value != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a break of a character other than 0, which SLAU445I table 22-8 says must \
                       be written",
            });
        }
        if self.stopped(cx, self.mode) {
            return Err(self.stopped_fault(
                "eUSCI_A turning on SMCLK, which a low-power mode stops, to transmit",
            ));
        }
        // "The MSB of UCAxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.ctl0 & ctl0::UC7BIT != 0 { value & 0x7F } else { value };
        self.with_uart(cx, Uart::txbuf_write);
        Ok(())
    }

    /// A write to UCAxTXBUF in SPI mode. One that a 4-pin master's UCxSTE
    /// holds inactive, with UCSTEM clear, is undefined, SLAZ664S USCI50.
    fn spi_txbuf_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.master() && self.spi.held() {
            return Err(PeripheralFault::Undefined {
                what: "a write to UCxTXBUF while UCxSTE holds a 4-pin SPI master inactive, \
                       whose character SLAZ664S USCI50 says may not go out correctly",
            });
        }
        if self.master() && self.stopped(cx, self.mode) {
            return Err(self.stopped_fault(
                "eUSCI_A turning on SMCLK, which a low-power mode stops, to transmit",
            ));
        }
        if self.master() && self.on_modclk() {
            cx.report(Finding::erratum(cx.time(), USCI45));
        }
        // "The MSB of UCxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.ctl0 & ctl0::UC7BIT != 0 { value & 0x7F } else { value };
        self.with_spi(cx, Spi::txbuf_write);
        Ok(())
    }

    /// A read of UCAxRXBUF, which clears UCRXIFG and the error flags.
    fn rxbuf_read(&mut self, cx: &mut BusCx) -> u8 {
        match (self.enabled(), self.sync()) {
            (false, _) => self.rxbuf,
            (true, true) => self.with_spi(cx, Spi::rxbuf_read),
            (true, false) => self.with_uart(cx, |uart, regs, _| uart.rxbuf_read(regs)),
        }
    }

    /// Clear the enabled flag first in priority, as an access of UCAxIV
    /// does, and give what it read.
    fn iv_take(&mut self) -> u16 {
        let iv = self.iv();
        if iv != 0 {
            self.ifg &= !(1 << (iv / 2 - 1));
        }
        iv
    }

    /// The register at `addr`, if the access may be made.
    fn register(&self, addr: u32, size: Size) -> Result<(u32, Register), PeripheralFault> {
        let found = self.registers.iter().find(|&&(at, _)| at == addr & !1);
        let Some(&(at, register)) = found else {
            return Err(PeripheralFault::BadDataAddress { addr });
        };
        if size != Size::Half && !register.bytes() {
            return Err(PeripheralFault::Undefined {
                what: "a byte access to a register of eUSCI_A that SLAU445I table 22-7 gives as \
                       a word",
            });
        }
        Ok((addr - at, register))
    }

    /// What the register `register` reads, with UCAxIV's flag cleared.
    fn register_read(&mut self, register: Register, cx: &mut BusCx) -> u16 {
        match register {
            Register::Ctlw0 => u16::from(self.ctl0) << 8 | u16::from(self.ctl1),
            Register::Ctlw1 => self.ctlw1,
            Register::Brw => self.brw,
            Register::Mctlw => self.mctlw,
            Register::Statw => {
                // "When UCPEN = 0, UCPE is read as 0."
                let pe = match self.ctl0 & ctl0::UCPEN {
                    0 if !self.sync() => stat::UCPE,
                    _ => 0,
                };
                u16::from(self.stat & !pe | u8::from(self.busy()))
            }
            Register::Rxbuf => u16::from(self.rxbuf_read(cx)),
            Register::Txbuf => u16::from(self.txbuf),
            Register::Abctl => self.abctl,
            Register::Irctl => self.irctl,
            Register::Ie => u16::from(self.ie),
            Register::Ifg => u16::from(self.ifg),
            Register::Iv => self.iv_take(),
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (offset, register) = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = self.register_read(register, cx);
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
        let ctlw0 = u16::from(self.ctl0) << 8 | u16::from(self.ctl1);
        let old = match register {
            Register::Ctlw0 => ctlw0,
            Register::Brw => self.brw,
            Register::Irctl => self.irctl,
            _ => 0,
        };
        let value = lane_write(old, offset, size, value);
        match register {
            Register::Ctlw0 => self.ctlw0_write(value, cx)?,
            Register::Ctlw1 => self.ctlw1 = self.configure(self.ctlw1, value & UCGLIT)?,
            Register::Brw => self.brw = self.configure(self.brw, value)?,
            Register::Mctlw => self.mctlw = self.configure(self.mctlw, value & 0xFFF1)?,
            Register::Statw => self.statw_write(value as u8)?,
            Register::Rxbuf => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to UCAxRXBUF, which SLAU445I table 22-13 makes read-only",
                });
            }
            Register::Txbuf => self.txbuf_write(value as u8, cx)?,
            Register::Abctl if value & UCABDEN != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "eUSCI_A's automatic baud rate detection, UCABDEN set",
                });
            }
            Register::Abctl => self.abctl = self.configure(self.abctl, value & ABCTL)?,
            Register::Irctl if value & UCIREN != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "eUSCI_A's IrDA encoder and decoder, UCIREN set",
                });
            }
            Register::Irctl => self.irctl = self.configure(self.irctl, value)?,
            Register::Ie => self.ie = (value & self.flags()) as u8,
            Register::Ifg => self.ifg = (value & self.flags()) as u8,
            Register::Iv if self.sync() => _ = self.iv_take(),
            Register::Iv => self.ifg &= !self.ie,
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// SMCLK changed, or whether it runs, [`CLOCK_CHANGED`]: work the module
    /// out up to now, and go on with the new SMCLK, unless a character is
    /// being sent or received.
    fn signal(&mut self, signal: Told, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal != CLOCK_CHANGED || !self.enabled() || !self.counts() {
            return Ok(());
        }
        self.catch_up(cx)?;
        let clock = Some(cx.shared::<Shared>().clocks.get(Line::Smclk));
        let busy = self.uart.busy() || self.spi_view(Spi::needs_clock);
        if busy && (clock.map(Counted::Line) != self.clock || Regs::halted(cx, self.mode)) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of SMCLK, or of whether it runs, while eUSCI_A sends or receives \
                       a character",
            });
        }
        self.clock = clock.map(Counted::Line);
        self.uart.retime(self.clock);
        self.spi.retime(clock, self.master());
        Ok(())
    }

    /// UCAxIFG's flags request the interrupt with their enables.
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.ifg & self.ie != 0) << self.vector
    }

    /// The low-power mode may stop SMCLK, which the module requests while it
    /// is busy, unless SMCLKREQEN is clear.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let mode = mode.unwrap_or(0);
        if mode == self.mode {
            return Ok(false);
        }
        self.catch_up(cx)?;
        let busy = self.uart.busy() || self.spi_view(Spi::needs_clock);
        if busy && self.stopped(cx, mode) {
            return Err(self.stopped_fault(
                "eUSCI_A keeping SMCLK on, which a low-power mode stops with SMCLKREQEN clear, \
                 while it is busy",
            ));
        }
        self.mode = mode;
        Ok(true)
    }
}
