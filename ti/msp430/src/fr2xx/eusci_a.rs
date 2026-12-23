//! The enhanced universal serial communication interface A, eUSCI_A, in UART
//! mode. SLAU445I chapter 22, and SLASE59F section 6.10.8.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which hand the UART mode to [`crate::uart`] with
//! the registers it uses. Their bits are where USCI_A's are: UCAxCTLW0's high
//! byte is UCAxCTL0, its low byte UCAxCTL1, and UCAxSTATW's low byte UCAxSTAT.
//!
//! # Clock
//!
//! UCSSELx selects BRCLK: 10b and 11b select SMCLK, SLASE59F table 6-7. The
//! module counts it in a clock domain of its own, so TXD changes at its
//! edges, whatever MCLK. A character that the UART sends or receives on SMCLK
//! from the DCO before the FLL has locked is a finding, as its time is not
//! known: see [`crate::fr2xx::cs`]. In a low-power mode the module requests
//! its clock while it is busy, SLAU445I section 22.3.14, which SMCLKREQEN
//! grants, section 3.2.12.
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
//! # Interrupts
//!
//! UCAxIFG's flags request the module's one interrupt with their enables in
//! UCAxIE. UCAxIV gives the enabled flag first in priority: UCRXIFG 02h,
//! UCTXIFG 04h, UCSTTIFG 06h and UCTXCPTIFG 08h. A read of it clears that
//! flag, and a write clears all that are enabled, section 22.3.15.4.
//!
//! # Access
//!
//! The registers are words. Byte accesses reach UCAxCTLW0, UCAxBRW and
//! UCAxIRCTL, which table 22-7 names by their bytes too: a byte access to
//! another register faults.
//!
//! # Not modelled
//!
//! A fault: SPI mode, the multiprocessor formats and UCDORM, UCTXADDR,
//! automatic baud rate detection, the IrDA encoder and decoder, and BRCLK from
//! UCLK or MODCLK, UCSSELx 00b and 01b.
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
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Peripheral as Description};

use super::cs::Line;
use super::sys::Shared;
use super::{read_lane, write_lane};
use crate::bcs::{self, Counting, Tick};
use crate::port::Pins;
use crate::spi::Signal;
use crate::timer_a::Shared as _;
use crate::uart::{Generator, Registers as UartRegisters, Uart, ctl0, ctl1, flags, stat};

/// UCAxMCTLW's bits. SLAU445I section 22.4.4.
pub mod mctlw {
    pub const UCBRS: u16 = 0xFF00;
    pub const UCBRF: u16 = 0x00F0;
    pub const UCOS16: u16 = 0x0001;
}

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

/// fBITCLK, the most BITCLK may run at. SLASE59F table 5-14.
const BITCLK_MAX: u64 = 5_000_000;

/// What a change of the configuration while UCSWRST is clear faults with.
const CONFIGURING: PeripheralFault = PeripheralFault::Undefined {
    what: "a change of eUSCI_A's configuration while UCSWRST is clear, which SLAU445I section \
           22.3.1 says to make with it set",
};

/// What a finding of the module names as having noticed it.
const BY: &str = "eUSCI_A";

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
    clock: Option<Tick>,
    /// The low-power mode, SR's bits 7:4 shifted down, while the core
    /// sleeps.
    mode: u32,
    /// The module's clock domain.
    counting: Counting,
    uart: Uart,
}

pub type EusciA = Async<Regs>;

/// eUSCI_A `description` of `device`, which reads its inputs from the pins
/// in `pins` and drives TXD on `txd` with `driver`.
pub fn new(
    device: &Chip,
    description: &Description,
    pins: &Pins,
    (txd, driver): (NetId, DriverId),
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
        mode: 0,
        counting: Counting::default(),
        uart: Uart::new(name, rxd, txd),
    };
    Ok(Async::new(regs, move |cx| behaviour(cx, driver)))
}

/// Keep the registers worked out and drive TXD: again after a write, after
/// the core sleeps or wakes, after its clock changes, at the next thing that
/// happens, and at a change of RXD.
async fn behaviour(cx: Cx<Regs>, driver: DriverId) {
    let mut driven = None;
    loop {
        let (wake, drive, input) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            regs.counting.follow(regs.clock, bus);
            let next = regs.uart_view(|uart, uart_regs| uart.next(uart_regs, bus));
            let input = regs.uart_view(Uart::rx_net);
            (next.map(|time| bus.clock.edge_at_or_after(time)), regs.drive(), input)
        });
        if driven != Some(drive) {
            driven = Some(drive);
            cx.drive(driver, drive);
        }
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let waits = waits.chain(wake.map(|cycle| cx.until(cycle)));
        first(waits.chain(input.map(|net| cx.changed(net)))).await;
    }
}

impl Regs {
    fn enabled(&self) -> bool {
        self.ctl1 & ctl1::UCSWRST == 0
    }

    /// The BRCLK line that UCSSELx selects, if it is SMCLK.
    fn line(&self) -> Option<bcs::Line> {
        (self.ctl1 & ctl1::UCSSEL & 0x80 != 0).then_some(bcs::Line::Smclk)
    }

    /// BRCLK is stopped by the low-power mode.
    fn halted(cx: &BusCx, mode: u32) -> bool {
        cx.shared::<Shared>().stops(bcs::Line::Smclk, mode)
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
        let halted = Regs::halted(cx, self.mode);
        let (mut ctl1, mut stat, mut rxbuf, mut ifg) = (self.ctl1, self.stat, self.rxbuf, self.ifg);
        let mut regs = self.uart_registers((&mut ctl1, &mut stat, &mut rxbuf, &mut ifg), halted);
        let value = f(&mut self.uart, &mut regs, cx);
        (self.ctl1, self.stat, self.rxbuf, self.ifg) = (ctl1, stat, rxbuf, ifg);
        value
    }

    /// `f` with the UART and a copy of the registers it uses.
    fn uart_view<T>(&self, f: impl FnOnce(&Uart, &UartRegisters) -> T) -> T {
        let (mut ctl1, mut stat, mut rxbuf, mut ifg) = (self.ctl1, self.stat, self.rxbuf, self.ifg);
        let regs = self.uart_registers((&mut ctl1, &mut stat, &mut rxbuf, &mut ifg), false);
        f(&self.uart, &regs)
    }

    /// The level that TXD is driven with: unknown in reset, and the UART's
    /// otherwise.
    fn drive(&self) -> Drive {
        match self.enabled() {
            false => Drive::Unknown,
            true => self.uart.drive(),
        }
    }

    /// Work the module out up to `cx`'s time. A character under way on
    /// SMCLK whose frequency is not known is a finding.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Ok(());
        }
        self.with_uart(cx, Uart::catch_up::<Shared>)?;
        if self.uart.busy() && !cx.shared::<Shared>().clocks.known_at(Line::Smclk, cx.time()) {
            cx.report(Finding::unknown_frequency(cx.time(), BY));
        }
        Ok(())
    }

    // ---- interrupts ----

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
        if self.ctl0 & ctl0::UCSYNC != 0 {
            return Err(PeripheralFault::Unmodelled { what: "eUSCI_A's SPI mode" });
        }
        if self.ctl0 & ctl0::UCMODE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_A's multiprocessor formats and automatic baud rate detection, \
                       UCMODEx not 0",
            });
        }
        if self.line().is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_A counting UCLK or MODCLK, UCSSELx 00b or 01b",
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
        let hz = cx.shared::<Shared>().clocks.get(Line::Smclk).hz;
        let bitclk = hz / u64::from(self.brw) / if oversampling { 16 } else { 1 };
        if bitclk > BITCLK_MAX {
            return Err(PeripheralFault::Undefined {
                what: "a BITCLK above fBITCLK, 5 MHz in SLASE59F table 5-14",
            });
        }
        Ok(())
    }

    /// Release the module from reset, as clearing UCSWRST does, and have the
    /// clock system keep BRCLK.
    fn release(&mut self, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        self.clock = Some(shared.clocks.get(Line::Smclk));
        shared.clocks.count(&self.name, Some(Line::Smclk));
        self.uart.start(self.clock, cx.time());
    }

    /// A write of `value` to a register that may only change in reset,
    /// which holds `old`.
    fn configure(&self, old: u16, value: u16) -> Result<u16, PeripheralFault> {
        match self.enabled() && value != old {
            true => Err(CONFIGURING),
            false => Ok(value),
        }
    }

    fn write_ctlw0(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (high, low) = ((value >> 8) as u8, value as u8);
        if low & ctl1::UCDORM != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "UCDORM, the dormant mode of eUSCI_A's multiprocessor formats",
            });
        }
        if low & ctl1::UCTXADDR != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "UCTXADDR, the address of eUSCI_A's multiprocessor formats",
            });
        }
        let releasing = !self.enabled() && low & ctl1::UCSWRST == 0;
        let staying = self.enabled() && low & ctl1::UCSWRST == 0;
        if staying && (high != self.ctl0 || (self.ctl1 ^ low) & ctl1::UCSSEL != 0) {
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
        if self.stat & !value & stat::UCOE != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a clear of UCOE by software, after which SLAU445I section 22.4.5 says it \
                       does not function correctly",
            });
        }
        self.stat = value & !stat::UCBUSY;
        Ok(())
    }

    fn write_txbuf(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Err(PeripheralFault::Undefined {
                what: "a write to UCAxTXBUF while UCSWRST holds eUSCI_A in reset",
            });
        }
        if self.ctl1 & ctl1::UCTXBRK != 0 && value != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a break of a character other than 0, which SLAU445I table 22-8 says must \
                       be written",
            });
        }
        if Regs::halted(cx, self.mode) {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_A turning on SMCLK, which a low-power mode stops, to transmit",
            });
        }
        // "The MSB of UCAxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.ctl0 & ctl0::UC7BIT != 0 { value & 0x7F } else { value };
        self.with_uart(cx, Uart::write_txbuf);
        Ok(())
    }

    /// A read of UCAxRXBUF, which clears UCRXIFG and the error flags.
    fn read_rxbuf(&mut self, cx: &mut BusCx) -> u8 {
        match self.enabled() {
            true => self.with_uart(cx, |uart, regs, _| uart.read_rxbuf(regs)),
            false => self.rxbuf,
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
                what: "a byte access to a register of eUSCI_A that SLAU445I table 22-7 gives as \
                       a word",
            });
        }
        Ok((addr - at, register))
    }

    /// What the register `register` reads, with UCAxIV's flag cleared.
    fn read_register(&mut self, register: Register, cx: &mut BusCx) -> u16 {
        match register {
            Register::Ctlw0 => u16::from(self.ctl0) << 8 | u16::from(self.ctl1),
            Register::Ctlw1 => self.ctlw1,
            Register::Brw => self.brw,
            Register::Mctlw => self.mctlw,
            Register::Statw => {
                // "When UCPEN = 0, UCPE is read as 0."
                let pe = if self.ctl0 & ctl0::UCPEN == 0 { stat::UCPE } else { 0 };
                u16::from(self.stat & !pe | u8::from(self.uart.busy()))
            }
            Register::Rxbuf => u16::from(self.read_rxbuf(cx)),
            Register::Txbuf => u16::from(self.txbuf),
            Register::Abctl => self.abctl,
            Register::Irctl => self.irctl,
            Register::Ie => u16::from(self.ie),
            Register::Ifg => u16::from(self.ifg),
            Register::Iv => {
                let iv = self.iv();
                if iv != 0 {
                    self.ifg &= !(1 << (iv / 2 - 1));
                }
                iv
            }
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (offset, register) = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = self.read_register(register, cx);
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
        let ctlw0 = u16::from(self.ctl0) << 8 | u16::from(self.ctl1);
        let old = match register {
            Register::Ctlw0 => ctlw0,
            Register::Brw => self.brw,
            Register::Irctl => self.irctl,
            _ => 0,
        };
        let value = write_lane(old, offset, size, value);
        match register {
            Register::Ctlw0 => self.write_ctlw0(value, cx)?,
            Register::Ctlw1 => self.ctlw1 = self.configure(self.ctlw1, value & UCGLIT)?,
            Register::Brw => self.brw = self.configure(self.brw, value)?,
            Register::Mctlw => self.mctlw = self.configure(self.mctlw, value & 0xFFF1)?,
            Register::Statw => self.write_statw(value as u8)?,
            Register::Rxbuf => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to UCAxRXBUF, which SLAU445I table 22-13 makes read-only",
                });
            }
            Register::Txbuf => self.write_txbuf(value as u8, cx)?,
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
            Register::Ie => self.ie = (value & FLAGS) as u8,
            Register::Ifg => self.ifg = (value & FLAGS) as u8,
            Register::Iv => self.ifg &= !self.ie,
        }
        Ok(())
    }
}

impl Registers for Regs {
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
        if self.uart.busy() && Regs::halted(cx, mode) {
            return Err(PeripheralFault::Unmodelled {
                what: "eUSCI_A keeping SMCLK on, which a low-power mode stops with SMCLKREQEN \
                       clear, while it is busy",
            });
        }
        self.mode = mode;
        Ok(true)
    }
}
