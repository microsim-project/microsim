//! USCI_A, such as the MSP430G2553's USCI_A0, in UART mode, SLAU144K
//! chapter 15, and in SPI mode, UCSYNC set, which [`crate::spi`] models.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out what the transmitter and the
//! receiver have done from the edges of BRCLK and the level of RXD since
//! they last looked, at each access and when the function wakes for the
//! next thing that happens.
//!
//! The UART mode is [`crate::uart`]'s, which this hands the registers
//! that it uses. UCSSELx selects BRCLK, ACLK or SMCLK as the basic clock
//! module gives them (see [`crate::bcs`]), or UCLK, the rising edges at
//! UCAxCLK while its port gives the pin to USCI, of a clock or of pulses
//! that the board drives there (see [`crate::pin_clock::Rises`]). SLAS735J
//! gives fUSCI only with SMCLK as the condition, as fSYSTEM at most, so a
//! UCLK faster than the fSYSTEM that the speed grade allows at VCC is a
//! finding, as is a pulse shorter than such a clock's, or a bit that UCLK's
//! pulses make shorter than fmax,BITCLK allows. UCBRSx selects the modulation
//! of SLAU144K table 15-2. TXD is driven on a net of its own, named like
//! `USCI_A0.TXD`, which the port of its pin drives the pin from (see
//! [`crate::port`]). The receiver's deglitch time is 50 to 600 ns, SLAS735J's
//! "USCI (UART Mode)".
//!
//! # Reset and interrupts
//!
//! UCSWRST holds the module in reset, set by a PUC, and a set of it clears
//! UCAxRXIE, UCAxTXIE, UCAxRXIFG and the error flags and sets UCAxTXIFG
//! (section 15.3.1). The flags and enables are in IE2 and IFG2, which
//! request the interrupts (see [`crate::sfr`]).
//!
//! The registers are of an 8-bit peripheral module, which byte
//! instructions access: a word access faults.
//!
//! Not modelled, and a fault: the multiprocessor formats and UCDORM,
//! UCTXADDR, automatic baud rate detection, the IrDA encoder and decoder,
//! and an SMCLK that SCG1 stops, which USCI would turn on
//! again for the whole chip (sections 15.3.14 and 16.3.7). So is a change of
//! BRCLK while a character is sent or received, which SLAU144K does not
//! cover: the bits would stretch from the change on. Between characters the
//! module goes on with the new BRCLK, which the basic clock module signals:
//! see [`crate::bcs::CLOCK_CHANGED`].
//!
//! The module counts BRCLK in a clock domain of its own, so its pins change
//! at BRCLK's edges, whatever MCLK (see [`crate::bcs::Counting`]). While
//! UCAxCLK carries pulses rather than a clock, TXD changes at their rises,
//! between MCLK's edges. An SPI slave follows MCLK.
//!
//! In SPI mode, UCMODEx = 3, which is I2C on USCI_B only, and a UCAxMCTL
//! other than 0, which "should be cleared when using SPI mode", are
//! undefined and fault (sections 16.3.6 and 16.4.1).
//!
//! What SLAU144K leaves unsettled faults too: a change of the configuration
//! while UCSWRST is clear, which section 15.3.1 says to make with it set, a
//! write to UCAxTXBUF in reset, a break of a character other than 0, a
//! clear of UCOE by software, which "will not function properly", a UCBRx
//! below 3 in low-frequency mode, which may give at most a third of BRCLK,
//! and a BITCLK above SLAS735J's 2 MHz. So does clearing UCSWRST after the
//! interrupt enables or flags were written while it held them reset.

// TODO: measure on an MSP430G2553 how many cycles of BRCLK after a write to
// UCAxTXBUF the start bit begins, when UCAxRXIFG is set after the stop bit,
// the synchronisation of the start edge to BRCLK, what TXD is while
// UCSWRST is set, whether UCFE and UCPE are set for a character that
// UCRXEIE = 0 rejects, and what a break with UCSPB set is. The model has the
// start bit at the next edge of BRCLK, the flag at the stop bit's last
// sample, the start edge at the next edge of BRCLK, TXD unknown in reset,
// the flags set, and a break of all the frame's bits.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal as Told, Size};
use microsim_core::sim::net::{Drive, DriverId, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Peripheral as Description};

use crate::bcs::{CLOCK_CHANGED, Counting, Line};
use crate::pin_clock::{Counted, Limit, Rises};
use crate::port::{Pin, Pins};
use crate::sfr::{IE2, IFG2, Shared};
use crate::spi::{self, Drivers, Family, Registers as SpiRegisters, Signal, Signals, Spi};
use crate::uart::{Generator, Registers as UartRegisters, Uart};
pub use crate::uart::{ctl0, ctl1, stat};

/// UCAxMCTL's bits. SLAU144K section 15.4.5.
pub mod mctl {
    pub const UCBRF: u8 = 0xF0;
    pub const UCBRS: u8 = 0x0E;
    pub const UCOS16: u8 = 0x01;
}

/// UCAxIRTCTL's UCIREN. SLAU144K section 15.4.9.
const UCIREN: u8 = 0x01;
/// UCAxABCTL's UCABDEN. SLAU144K section 15.4.11.
const UCABDEN: u8 = 0x01;
/// UCAxABCTL's UCSTOE and UCBTOE.
const TIMEOUTS: u8 = 0x0C;
/// UCAxABCTL's bits that hold what is written.
const ABCTL: u8 = 0x3D;

/// UCA0RXIE and UCA0RXIFG in IE2 and IFG2. SLAU144K section 15.4.12.
const RX: u8 = 0x01;
/// UCA0TXIE and UCA0TXIFG in IE2 and IFG2.
const TX: u8 = 0x02;

/// For each UCBRSx, the bits of a character that are a BRCLK, or in
/// oversampling mode a BITCLK16, longer: bit n for bit n, the start bit 0.
/// SLAU144K table 15-2.
const UCBRS: [u8; 8] = [0x00, 0x02, 0x22, 0x2A, 0xAA, 0xAE, 0xEE, 0xFE];

/// tτ, the UART receive deglitch time: a shorter low pulse on RXD may or
/// may not start a character, and one shorter than the minimum does not.
/// SLAS735J "USCI (UART Mode)".
const DEGLITCH: (Time, Time) = (Time::from_ns(50), Time::from_ns(600));

/// What names UCLK in a finding.
const BY_UCLK: &str = "USCI's UCLK";

/// What a change of the configuration while UCSWRST is clear faults with.
const CONFIGURING: PeripheralFault = PeripheralFault::Undefined {
    what: "a change of USCI's configuration while UCSWRST is clear, which SLAU144K section \
           15.3.1 says to make with it set",
};

/// A register of USCI_A in UART mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Abctl,
    Irtctl,
    Irrctl,
    Ctl0,
    Ctl1,
    Br0,
    Br1,
    Mctl,
    Stat,
    Rxbuf,
    Txbuf,
}

impl Register {
    /// The register that the description names `name`, of USCI_A `n`, such
    /// as UCA0CTL1.
    fn named(n: &str, name: &str) -> Option<Register> {
        Some(match name.strip_prefix("UCA")?.strip_prefix(n)? {
            "ABCTL" => Register::Abctl,
            "IRTCTL" => Register::Irtctl,
            "IRRCTL" => Register::Irrctl,
            "CTL0" => Register::Ctl0,
            "CTL1" => Register::Ctl1,
            "BR0" => Register::Br0,
            "BR1" => Register::Br1,
            "MCTL" => Register::Mctl,
            "STAT" => Register::Stat,
            "RXBUF" => Register::Rxbuf,
            "TXBUF" => Register::Txbuf,
            _ => return None,
        })
    }
}

#[derive(Clone, Debug)]
pub struct Regs {
    /// The module's name, like USCI_A0, as it uses a clock and its pins.
    name: String,
    /// Each register's address.
    registers: Vec<(u32, Register)>,
    ctl0: u8,
    ctl1: u8,
    /// UCAxBR1 and UCAxBR0, UCBRx.
    br: u16,
    mctl: u8,
    /// UCAxSTAT, without UCBUSY.
    stat: u8,
    rxbuf: u8,
    txbuf: u8,
    abctl: u8,
    irtctl: u8,
    irrctl: u8,
    /// BRCLK, while UCSWRST is clear, unless it has no oscillator.
    clock: Option<Counted>,
    /// The time up to which what UCAxCLK reads is checked, while the UART
    /// counts it.
    uclk_seen: Time,
    /// SCG1 is set: SMCLK is off.
    smclk_off: bool,
    /// The module's clock domain.
    counting: Counting,
    /// UCAxCLK, which UCLK comes from, and the fastest clock it may carry.
    uclk: (Signal, Limit),
    /// UART mode, UCSYNC clear.
    uart: Uart,
    /// SPI mode, UCSYNC set.
    spi: Spi,
}

pub type Usci = Async<Regs>;

/// USCI_A `description` of `device`, which reads its inputs from the pins
/// in `pins`, drives TXD on `txd` with `driver`, and its SPI outputs with
/// `drivers`. UCLK may run up to `limit`.
pub fn new(
    device: &Chip,
    description: &Description,
    pins: &Pins,
    (txd, driver): (NetId, DriverId),
    (drivers, limit): (Drivers, Limit),
) -> Result<Usci, String> {
    let name = &description.name;
    if description.n.as_deref() != Some("0") {
        return Err(format!("{name}'s flags are not those of USCI_A0 in IE2 and IFG2"));
    }
    let mut registers = Vec::new();
    for register in &description.registers {
        let Some(which) = Register::named("0", &register.name) else {
            return Err(format!("{name} has a register {} that USCI_A has not", register.name));
        };
        registers.push((register.address, which));
    }
    let rxd = Signal::of(device, name, "RXD", pins).pin;
    let spi = Spi::new(Signals::of(device, name, pins), true);
    let regs = Regs {
        name: name.clone(),
        registers,
        ctl0: 0,
        ctl1: ctl1::UCSWRST,
        br: 0,
        mctl: 0,
        stat: 0,
        rxbuf: 0,
        txbuf: 0,
        abctl: 0,
        irtctl: 0,
        irrctl: 0,
        clock: None,
        uclk_seen: Time::ZERO,
        smclk_off: false,
        counting: Counting::default(),
        uclk: (Signal::of(device, name, "CLK", pins), limit),
        uart: Uart::new(name, rxd, txd),
        spi,
    };
    // The function runs at a change of UCAxCLK between the chip's edges, for
    // a bit that starts at a rise of UCLK while it carries pulses.
    Ok(Async::new(regs, move |cx| behaviour(cx, driver, drivers)).between_edges())
}

/// Keep the registers worked out and drive the outputs: again after a
/// write, after the core sleeps or wakes, after its clock changes, at the next
/// thing that happens, and at a change of an input.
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
            let clock = regs.clock.filter(|_| regs.enabled());
            regs.counting.follow(clock.and_then(|clock| clock.tick(bus.nets)), bus);
            pulses = regs.on_pulses();
            let spi = regs.spi_view(|spi, spi_regs| spi.next(spi_regs, bus));
            let uart = regs.uart_view(|uart, uart_regs| uart.next(uart_regs, bus));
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

    /// Whether SPI mode runs.
    fn spi_on(&self) -> bool {
        self.sync() && self.enabled()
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

    /// `f` with the UART, the registers it uses, and `cx`, whose UCA0RXIFG
    /// and UCA0TXIFG in IFG2 are the UART's flags.
    fn with_uart<T>(
        &mut self,
        cx: &mut BusCx,
        f: impl FnOnce(&mut Uart, &mut UartRegisters, &mut BusCx) -> T,
    ) -> T {
        let mut flags = cx.shared::<Shared>().flags((RX, TX));
        let before = flags;
        let halted = self.halted();
        let (brs, brf, os16) = self.modulation();
        let mut regs = UartRegisters {
            ctl0: self.ctl0,
            ctl1: &mut self.ctl1,
            br: self.br,
            brs,
            brf,
            os16,
            generator: Generator::Usci,
            stat: &mut self.stat,
            rxbuf: &mut self.rxbuf,
            txbuf: self.txbuf,
            flags: &mut flags,
            deglitch: DEGLITCH,
            halted,
        };
        let value = f(&mut self.uart, &mut regs, cx);
        if flags != before {
            cx.shared_mut::<Shared>().flags_set((RX, TX), flags);
        }
        value
    }

    /// `f` with the UART and a copy of the registers it uses.
    fn uart_view<T>(&self, f: impl FnOnce(&Uart, &UartRegisters) -> T) -> T {
        let (mut ctl1, mut stat, mut rxbuf, mut flags) = (self.ctl1, self.stat, self.rxbuf, 0);
        let (brs, brf, os16) = self.modulation();
        let regs = UartRegisters {
            ctl0: self.ctl0,
            ctl1: &mut ctl1,
            br: self.br,
            brs,
            brf,
            os16,
            generator: Generator::Usci,
            stat: &mut stat,
            rxbuf: &mut rxbuf,
            txbuf: self.txbuf,
            flags: &mut flags,
            deglitch: DEGLITCH,
            halted: self.halted(),
        };
        f(&self.uart, &regs)
    }

    /// The bits that UCBRSx makes longer, UCBRFx and UCOS16.
    fn modulation(&self) -> (u8, u8, bool) {
        let brs = UCBRS[usize::from((self.mctl & mctl::UCBRS) >> 1)];
        (brs, (self.mctl & mctl::UCBRF) >> 4, self.mctl & mctl::UCOS16 != 0)
    }

    /// The line that UCSSELx selects, if it is ACLK or SMCLK.
    fn line(&self) -> Option<Line> {
        match self.ctl1 & ctl1::UCSSEL {
            0 => None,
            ctl1::UCSSEL_ACLK => Some(Line::Aclk),
            _ => Some(Line::Smclk),
        }
    }

    fn busy(&self) -> bool {
        self.uart.busy() || self.spi.busy()
    }

    /// The number of data bits.
    fn data_bits(&self) -> usize {
        if self.ctl0 & ctl0::UC7BIT != 0 { 7 } else { 8 }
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

    /// Work the module out up to [`Regs::now`].
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.spi_on() {
            return self.with_spi(cx, Spi::catch_up::<Shared>);
        }
        let to = self.now(cx);
        self.with_uart(cx, |uart, regs, cx| uart.catch_up::<Shared>(regs, cx, to))
    }

    // ---- configuration ----

    /// Hold the module in reset, as setting UCSWRST does. Section 15.3.1.
    fn hold(&mut self, cx: &mut BusCx) {
        self.clock = None;
        self.uart.stop();
        self.spi.stop();
        self.stat &= !(stat::UCRXERR | stat::UCBRK | stat::UCPE | stat::UCOE | stat::UCFE);
        self.abctl &= !TIMEOUTS;
        let shared = cx.shared_mut::<Shared>();
        shared.sfr[IE2] &= !(RX | TX);
        shared.sfr[IFG2] = shared.sfr[IFG2] & !RX | TX;
        shared.clocks.count(&self.name, None);
    }

    /// Whether the oversampling mode is on, and the BRCLKs of a BITCLK16
    /// period before its modulation: UCBRx, or 1 where it bypasses the first
    /// stage. Section 15.3.9.2.
    fn oversampling(&self) -> Option<u64> {
        (self.mctl & mctl::UCOS16 != 0).then_some(u64::from(self.br.max(1)))
    }

    /// Check what the registers set up, as UCSWRST is cleared.
    fn check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if shared.sfr[IE2] & (RX | TX) != 0 || shared.sfr[IFG2] & (RX | TX) != TX {
            return Err(PeripheralFault::Undefined {
                what: "clearing UCSWRST after USCI's interrupt enables or flags were written \
                       while it held them reset, which SLAU144K section 15.3.1 does not settle",
            });
        }
        if self.sync() {
            return self.spi_check(cx);
        }
        if self.ctl0 & ctl0::UCMODE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI_A's multiprocessor formats and automatic baud rate detection, \
                       UCMODEx not 0",
            });
        }
        if self.oversampling().is_none() && self.br < 3 {
            return Err(PeripheralFault::Undefined {
                what: "a UCBRx below 3 in low-frequency mode, where SLAU144K section 15.3.9.1 \
                       gives at most a third of BRCLK",
            });
        }
        if let Some(clock) = self.brclk(cx)?.0.and_then(|clock| clock.tick(cx.nets)) {
            if clock.phase > cx.time() {
                return Err(PeripheralFault::Unmodelled {
                    what: "USCI counting a clock whose crystal is starting",
                });
            }
            let bitclk = match self.oversampling() {
                None => clock.hz / u64::from(self.br),
                Some(prescale) => clock.hz / prescale / 16,
            };
            if bitclk > Generator::Usci.bitclk_max() {
                return Err(PeripheralFault::Undefined {
                    what: "a BITCLK above fmax,BITCLK, 2 MHz in SLAS735J",
                });
            }
        }
        Ok(())
    }

    /// Check what the registers set up for SPI mode, as UCSWRST is cleared.
    fn spi_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.ctl0 & ctl0::UCMODE == ctl0::UCMODE {
            return Err(PeripheralFault::Undefined {
                what: "UCMODEx = 3 with UCSYNC set, I2C mode, which USCI_A has not",
            });
        }
        if self.mctl != 0 {
            return Err(PeripheralFault::Undefined {
                what: "UCAxMCTL set in SPI mode, where SLAU144K section 16.3.6 says it should be \
                       cleared",
            });
        }
        let clock = self.spi_line().and_then(|line| cx.shared::<Shared>().clocks.get(line));
        if self.ctl0 & spi::ctl0::UCMST != 0 {
            if self.line().is_none() {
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
        self.spi_view(|_, regs| Spi::check(regs))
    }

    /// The line that BRCLK comes from in SPI mode: none in slave mode,
    /// where UCxCLK clocks the module.
    fn spi_line(&self) -> Option<Line> {
        self.line().filter(|_| self.ctl0 & spi::ctl0::UCMST != 0)
    }

    /// BRCLK in UART mode, if it has an oscillator, and a finding of what
    /// UCLK reads now. UCLK is the rises at UCAxCLK, which its port has to
    /// give the module.
    fn brclk(&self, cx: &BusCx) -> Result<(Option<Counted>, Option<Finding<()>>), PeripheralFault> {
        if let Some(line) = self.line() {
            return Ok((cx.shared::<Shared>().clocks.get(line).map(Counted::Line), None));
        }
        let (Signal { name, pin }, limit) = &self.uclk;
        let Some(pin) = *pin else {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI counting UCLK, which no pin of the package carries",
            });
        };
        if !cx.shared::<Shared>().inputs.contains(name) {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI counting UCLK at a pin that its port does not give to USCI",
            });
        }
        let rises = Rises(pin);
        let finding = rises.check_at(cx.nets, limit, (cx.time(), BY_UCLK));
        Ok((Some(Counted::Pin(rises)), finding))
    }

    /// The pin of UCLK, while the UART counts it.
    fn uclk_pin(&self) -> Option<Pin> {
        let counts = self.enabled() && !self.sync() && self.line().is_none();
        self.uclk.0.pin.filter(|_| counts)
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

    /// The line that BRCLK comes from while UCSWRST is clear, if the module
    /// counts it.
    fn counted(&self) -> Option<Line> {
        if self.sync() { self.spi_line() } else { self.line() }
    }

    /// The address at which the basic clock module signals a change of
    /// BRCLK: the first register's.
    fn base(&self) -> u32 {
        self.registers.first().map_or(0, |&(addr, _)| addr)
    }

    /// Release the module from reset, as clearing UCSWRST does, and have the
    /// basic clock module keep BRCLK and signal a change of it.
    fn release(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let line = self.counted();
        let tick = line.and_then(|line| cx.shared::<Shared>().clocks.get(line));
        self.clock = tick.map(Counted::Line);
        if !self.sync() {
            let (clock, finding) = self.brclk(cx)?;
            if let Some(finding) = finding {
                cx.report(finding);
            }
            self.clock = clock;
            self.uclk_seen = cx.time();
        }
        let base = self.base();
        cx.shared_mut::<Shared>().clocks.follow(&self.name, line, base);
        let clock = self.clock;
        if self.sync() {
            self.with_spi(cx, |spi, regs, cx| spi.start(regs, tick, cx));
        } else {
            self.uart.start(clock, cx.time());
        }
        Ok(())
    }

    /// The register at `addr`, if the access may be made.
    fn register(&self, addr: u32, size: Size) -> Result<Register, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Undefined {
                what: "a word access to USCI's byte registers",
            });
        }
        let found = self.registers.iter().find(|&&(at, _)| at == addr);
        found.map(|&(_, register)| register).ok_or(PeripheralFault::BadDataAddress { addr })
    }

    /// A write of `value` to a register that may only change in reset,
    /// which holds `old`.
    fn configure(&self, old: u8, value: u8) -> Result<u8, PeripheralFault> {
        match self.enabled() && value != old {
            true => Err(CONFIGURING),
            false => Ok(value),
        }
    }

    fn ctl1_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.sync() && value & ctl1::UCDORM != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "UCDORM, the dormant mode of USCI's multiprocessor formats",
            });
        }
        if !self.sync() && value & ctl1::UCTXADDR != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "UCTXADDR, the address of USCI's multiprocessor formats",
            });
        }
        let releasing = !self.enabled() && value & ctl1::UCSWRST == 0;
        if self.enabled() && value & ctl1::UCSWRST == 0 && (self.ctl1 ^ value) & ctl1::UCSSEL != 0 {
            return Err(CONFIGURING);
        }
        let old = std::mem::replace(&mut self.ctl1, value);
        if releasing {
            if let Err(fault) = self.check(cx) {
                self.ctl1 = old;
                return Err(fault);
            }
            self.release(cx)?;
        } else if old & ctl1::UCSWRST == 0 && value & ctl1::UCSWRST != 0 {
            self.hold(cx);
        }
        Ok(())
    }

    fn stat_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.enabled() && (self.stat ^ value) & stat::UCLISTEN != 0 {
            return Err(CONFIGURING);
        }
        if self.stat & !value & stat::UCOE != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a clear of UCOE by software, after which SLAU144K section 15.4.6 says it \
                       will not function correctly",
            });
        }
        self.stat = value & !stat::UCBUSY;
        Ok(())
    }

    fn txbuf_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Err(PeripheralFault::Undefined {
                what: "a write to UCAxTXBUF while UCSWRST holds USCI in reset",
            });
        }
        if self.halted() && (!self.sync() || self.spi_line().is_some()) {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI turning on SMCLK, which SCG1 stops, to transmit",
            });
        }
        if self.sync() {
            self.txbuf = if self.data_bits() == 7 { value & 0x7F } else { value };
            self.with_spi(cx, Spi::txbuf_write);
            return Ok(());
        }
        if self.ctl1 & ctl1::UCTXBRK != 0 && value != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a break of a character other than 0, which SLAU144K section 15.4.2 says \
                       must be written",
            });
        }
        // "The MSB of UCAxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.data_bits() == 7 { value & 0x7F } else { value };
        self.with_uart(cx, Uart::txbuf_write);
        Ok(())
    }

    /// A read of UCAxRXBUF, which clears UCAxRXIFG and the error flags.
    /// Section 15.4.7.
    fn rxbuf_read(&mut self, cx: &mut BusCx) -> u8 {
        if self.spi_on() {
            return self.with_spi(cx, Spi::rxbuf_read);
        }
        self.with_uart(cx, |uart, regs, _| uart.rxbuf_read(regs))
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = match register {
            Register::Abctl => self.abctl,
            Register::Irtctl => self.irtctl,
            Register::Irrctl => self.irrctl,
            Register::Ctl0 => self.ctl0,
            Register::Ctl1 => self.ctl1,
            Register::Br0 => self.br as u8,
            Register::Br1 => (self.br >> 8) as u8,
            Register::Mctl => self.mctl,
            Register::Stat => {
                // "When UCPEN = 0, UCPE is read as 0."
                let pe = match self.ctl0 & ctl0::UCPEN {
                    0 if !self.sync() => stat::UCPE,
                    _ => 0,
                };
                self.stat & !pe | u8::from(self.busy())
            }
            Register::Rxbuf => self.rxbuf_read(cx),
            Register::Txbuf => self.txbuf,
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
        let value = value as u8;
        match register {
            Register::Abctl if value & UCABDEN != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "USCI's automatic baud rate detection, UCABDEN set",
                });
            }
            Register::Abctl => self.abctl = value & ABCTL,
            Register::Irtctl if value & UCIREN != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "USCI's IrDA encoder and decoder, UCIREN set",
                });
            }
            Register::Irtctl => self.irtctl = value,
            Register::Irrctl => self.irrctl = value,
            Register::Ctl0 => self.ctl0 = self.configure(self.ctl0, value)?,
            Register::Ctl1 => self.ctl1_write(value, cx)?,
            Register::Br0 => {
                let low = self.configure(self.br as u8, value)?;
                self.br = self.br & 0xFF00 | u16::from(low);
            }
            Register::Br1 => {
                let high = self.configure((self.br >> 8) as u8, value)?;
                self.br = self.br & 0x00FF | u16::from(high) << 8;
            }
            Register::Mctl => self.mctl = self.configure(self.mctl, value)?,
            Register::Stat => self.stat_write(value)?,
            Register::Rxbuf => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to UCAxRXBUF, which SLAU144K table 15-6 makes read-only",
                });
            }
            Register::Txbuf => self.txbuf_write(value, cx)?,
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// BRCLK changed, [`CLOCK_CHANGED`]: work the module out up to now, and
    /// go on with the new one, unless a character is being sent or received.
    fn signal(&mut self, signal: Told, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal != CLOCK_CHANGED || !self.enabled() {
            return Ok(());
        }
        self.catch_up(cx)?;
        let clock = self.counted().and_then(|line| cx.shared::<Shared>().clocks.get(line));
        if clock.map(Counted::Line) == self.clock {
            return Ok(());
        }
        let busy = if self.sync() { self.spi_view(Spi::needs_clock) } else { self.busy() };
        if busy {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of BRCLK while USCI sends or receives a character",
            });
        }
        if clock.is_some_and(|clock| clock.phase > cx.time()) {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI counting a clock whose crystal is starting",
            });
        }
        self.clock = clock.map(Counted::Line);
        self.uart.retime(self.clock);
        self.spi.retime(clock, self.ctl0 & spi::ctl0::UCMST != 0);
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
        let uart = !self.sync() && self.busy();
        let busy = uart || self.spi_view(Spi::needs_clock);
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
pub(crate) mod tests;
