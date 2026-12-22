//! USCI_A, such as the MSP430G2553's USCI_A0, in UART mode, SLAU144K
//! chapter 15, and in SPI mode, UCSYNC set, which [`crate::spi`] models.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out what the transmitter and the
//! receiver have done from the edges of BRCLK and the level of RXD since
//! they last looked, at each access and when the function wakes for the
//! next thing that happens.
//!
//! # Clock
//!
//! UCSSELx selects BRCLK, ACLK or SMCLK as the basic clock module gives them
//! (see [`crate::bcs`]). The baud rate generator divides it by UCBRx with
//! the modulation that UCBRSx selects in low-frequency mode, UCOS16 = 0,
//! and by 16 times UCBRx with that of UCBRFx and UCBRSx in oversampling
//! mode, UCOS16 = 1, where a UCBRx of 0 or 1 leaves the first stage out:
//! tables 15-2 and 15-3, sections 15.3.9 to 15.3.11.
//!
//! # Transmitter
//!
//! A write to UCAxTXBUF clears UCAxTXIFG. The character moves to the shift
//! register at the next edge of BRCLK, or at the end of the last
//! character's stop bit, which sets UCAxTXIFG again (section 15.3.8). The
//! frame is a start bit, seven or eight data bits, LSB or MSB first, a parity
//! bit if UCPEN is set, and one or two stop bits (section 15.3.2). With
//! UCTXBRK set, the character, which must be 0, goes out as a break, all
//! bits low, and clears UCTXBRK (section 15.3.3.4). TXD is driven on a net
//! of its own, named like `USCI_A0.TXD`, which the port of its pin drives the
//! pin from (see [`crate::port`]). It is high while the transmitter is
//! idle.
//!
//! # Receiver
//!
//! RXD is the pin that the port gives USCI, or TXD with UCLISTEN set. A low
//! pulse shorter than the deglitch time is ignored, and one longer starts a
//! character at the next edge of BRCLK. A majority vote of three samples
//! decides each bit, the start bit too, which must be low or the receiver
//! waits for the next falling edge (sections 15.3.6, 15.3.7 and 15.3.12).
//! After the last stop bit's samples the character is complete: a low stop
//! bit sets UCFE, a parity bit that does not match UCPE, and a character
//! whose bits are all low UCBRK, with UCRXERR for UCFE and UCPE. The
//! character goes to UCAxRXBUF and sets UCAxRXIFG unless it has an error
//! and UCRXEIE is clear, or it is a break and UCBRKIE is set, which loads
//! 0. Loading a character that has not been read sets UCOE and UCRXERR. A
//! read of UCAxRXBUF clears UCAxRXIFG and the error flags (table 15-1,
//! sections 15.3.15.2 and 15.4.7).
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
//! the clock UCLK, and an SMCLK that SCG1 stops, which USCI would turn on
//! again for the whole chip (sections 15.3.14 and 16.3.7). The basic clock
//! module faults when BRCLK changes while UCSWRST is clear.
//!
//! The module counts BRCLK in a clock domain of its own, so its pins change
//! at BRCLK's edges, whatever MCLK (see [`crate::bcs::Counting`]). An SPI
//! slave follows MCLK.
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
//!
//! A write to UCAxTXBUF while it still holds a character is a finding, as
//! the datasheet says to wait for UCAxTXIFG, and so is a pulse on RXD
//! within SLAS735J's deglitch time of 50 to 600 ns, which may or may not
//! start a character. A sample of RXD that has no level the receiver knows
//! is a finding, as is a change of RXD to one.

// TODO: measure on an MSP430G2553 how many cycles of BRCLK after a write to
// UCAxTXBUF the start bit begins, when UCAxRXIFG is set after the stop bit,
// the synchronisation of the start edge to BRCLK, what TXD is while
// UCSWRST is set, whether UCFE and UCPE are set for a character that
// UCRXEIE = 0 rejects, and what a break with UCSPB set is. The model has the
// start bit at the next edge of BRCLK, the flag at the stop bit's last
// sample, the start edge at the next edge of BRCLK, TXD unknown in reset,
// the flags set, and a break of all the frame's bits.

use std::ops::{Bound, RangeBounds};

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Changes, Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Peripheral as Description};

use crate::bcs::{Counting, Line, Tick};
use crate::port::{Pin, Pins};
use crate::sfr::{IE2, IFG2, Shared};
use crate::spi::{self, Drivers, Registers as SpiRegisters, Signal, Signals, Spi};

/// UCAxCTL0's bits. SLAU144K section 15.4.1.
pub mod ctl0 {
    pub const UCPEN: u8 = 0x80;
    pub const UCPAR: u8 = 0x40;
    pub const UCMSB: u8 = 0x20;
    pub const UC7BIT: u8 = 0x10;
    pub const UCSPB: u8 = 0x08;
    pub const UCMODE: u8 = 0x06;
    pub const UCSYNC: u8 = 0x01;
}

/// UCAxCTL1's bits. SLAU144K section 15.4.2.
pub mod ctl1 {
    pub const UCSSEL: u8 = 0xC0;
    pub const UCSSEL_ACLK: u8 = 0x40;
    pub const UCRXEIE: u8 = 0x20;
    pub const UCBRKIE: u8 = 0x10;
    pub const UCDORM: u8 = 0x08;
    pub const UCTXADDR: u8 = 0x04;
    pub const UCTXBRK: u8 = 0x02;
    pub const UCSWRST: u8 = 0x01;
}

/// UCAxSTAT's bits. SLAU144K section 15.4.6.
pub mod stat {
    pub const UCLISTEN: u8 = 0x80;
    pub const UCFE: u8 = 0x40;
    pub const UCOE: u8 = 0x20;
    pub const UCPE: u8 = 0x10;
    pub const UCBRK: u8 = 0x08;
    pub const UCRXERR: u8 = 0x04;
    pub const UCADDR: u8 = 0x02;
    pub const UCBUSY: u8 = 0x01;
    /// The flags that a read of UCAxRXBUF clears.
    pub const CLEARED_BY_READ: u8 = UCFE | UCOE | UCPE | UCBRK | UCRXERR | UCADDR;
}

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

/// For each UCBRFx, the BITCLK16 periods of a bit that are a BRCLK longer:
/// bit n for the nth after the bit starts. SLAU144K table 15-3.
const UCBRF: [u16; 16] = [
    0x0000, 0x0002, 0x8002, 0x8006, 0xC006, 0xC00E, 0xE00E, 0xE01E, 0xF01E, 0xF03E, 0xF83E, 0xF87E,
    0xFC7E, 0xFCFE, 0xFEFE, 0xFFFE,
];

/// tτ, the UART receive deglitch time: a shorter low pulse on RXD may or
/// may not start a character, and one shorter than the minimum does not.
/// SLAS735J "USCI (UART Mode)".
const DEGLITCH: (Time, Time) = (Time::from_ns(50), Time::from_ns(600));

/// fmax,BITCLK, the most BITCLK may run at. SLAS735J "USCI (UART Mode)".
const BITCLK_MAX: u64 = 2_000_000;

/// What findings name as having noticed them.
const BY: &str = "a USCI's UART receiver";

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

/// The character in the transmit shift register.
#[derive(Clone, Debug)]
struct Sending {
    /// The levels of the frame's bits, from the start bit.
    bits: Vec<bool>,
    /// The bit that is going out.
    bit: usize,
    /// When it started.
    since: Time,
}

/// A character that the receiver is taking in.
#[derive(Clone, Copy, Debug)]
struct Receiving {
    /// The edge of BRCLK that the start edge was synchronised to.
    start: Time,
    /// The start bit's vote has found it low.
    started: bool,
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
    /// When UCAxTXBUF was written, while it holds a character that has not
    /// gone to the shift register.
    pending: Option<Time>,
    sending: Option<Sending>,
    receiving: Option<Receiving>,
    /// The time up to which the receiver has looked at RXD.
    seen: Time,
    /// UCAxRXBUF holds a character that has not been read.
    unread: bool,
    /// BRCLK, while UCSWRST is clear, unless it has no oscillator.
    clock: Option<Tick>,
    /// SCG1 is set: SMCLK is off.
    smclk_off: bool,
    /// The module's clock domain.
    counting: Counting,
    /// The pin that carries RXD, if the package bonds one.
    rxd: Option<Pin>,
    /// The net that TXD is driven on.
    txd: NetId,
    /// SPI mode, UCSYNC set.
    spi: Spi,
}

pub type Usci = Async<Regs>;

/// USCI_A `description` of `device`, which reads its inputs from the pins
/// in `pins`, drives TXD on `txd` with `driver`, and its SPI outputs with
/// `drivers`.
pub fn new(
    device: &Chip,
    description: &Description,
    pins: &Pins,
    (txd, driver): (NetId, DriverId),
    drivers: Drivers,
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
    let spi = Spi::new(Signals::of(device, name, pins), (RX, TX), true);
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
        pending: None,
        sending: None,
        receiving: None,
        seen: Time::ZERO,
        unread: false,
        clock: None,
        smclk_off: false,
        counting: Counting::default(),
        rxd,
        txd,
        spi,
    };
    Ok(Async::new(regs, move |cx| behaviour(cx, driver, drivers)))
}

/// Keep the registers worked out and drive the outputs: again after a
/// write, after the core sleeps or wakes, after its clock changes, at the next
/// thing that happens, and at a change of an input.
async fn behaviour(cx: Cx<Regs>, driver: DriverId, drivers: Drivers) {
    let (mut driven, mut spi_driven) = (None, None);
    loop {
        let (wake, drive, outputs, inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            let clock = regs.clock.filter(|_| regs.enabled());
            regs.counting.follow(clock, bus);
            let spi = regs.spi_view(|spi, spi_regs| spi.next(spi_regs, bus));
            let next = [regs.next_tx(), regs.next_rx(bus), spi].into_iter().flatten().min();
            let mut inputs: Vec<NetId> = regs.rx_net().into_iter().collect();
            inputs.extend(regs.spi_view(Spi::watched));
            let outputs = regs.spi_view(Spi::outputs);
            (next.map(|time| bus.clock.edge_at_or_after(time)), regs.drive(), outputs, inputs)
        });
        if driven != Some(drive) {
            driven = Some(drive);
            cx.drive(driver, drive);
        }
        drivers.drive(outputs, &mut spi_driven, |driver, drive| cx.drive(driver, drive));
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let waits = waits.chain(wake.map(|cycle| cx.until(cycle)));
        first(waits.chain(inputs.into_iter().map(|net| cx.changed(net)))).await;
    }
}

/// What the receiver takes RXD from.
#[derive(Clone, Copy)]
enum Rx {
    /// The pin, read by its thresholds.
    Pin(Pin),
    /// TXD inside the chip, with UCLISTEN set.
    Txd(NetId),
}

impl Rx {
    fn net(self) -> NetId {
        match self {
            Rx::Pin(pin) => pin.net,
            Rx::Txd(net) => net,
        }
    }

    /// RXD's level at `time`.
    fn level_at(self, nets: &Nets, time: Time) -> Level {
        match self {
            Rx::Pin(pin) => nets.reading_at(pin.input, time),
            Rx::Txd(net) => nets.level_at(net, time),
        }
    }

    /// RXD's changes at times in `range`.
    fn changes_in(self, nets: &Nets, range: impl RangeBounds<Time>) -> Changes<'_> {
        match self {
            Rx::Pin(pin) => nets.reading_changes_in(pin.input, range),
            Rx::Txd(net) => nets.changes_in(net, range),
        }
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

    /// The line that UCSSELx selects, if it is ACLK or SMCLK.
    fn line(&self) -> Option<Line> {
        match self.ctl1 & ctl1::UCSSEL {
            0 => None,
            ctl1::UCSSEL_ACLK => Some(Line::Aclk),
            _ => Some(Line::Smclk),
        }
    }

    /// BRCLK while the UART runs.
    fn running(&self) -> Option<Tick> {
        self.clock.filter(|_| self.enabled() && !self.sync() && !self.halted())
    }

    fn busy(&self) -> bool {
        let uart = self.pending.is_some() || self.sending.is_some() || self.receiving.is_some();
        uart || self.spi.busy()
    }

    /// The number of data bits.
    fn data_bits(&self) -> usize {
        if self.ctl0 & ctl0::UC7BIT != 0 { 7 } else { 8 }
    }

    /// The number of bits of a frame, from the start bit to the last stop
    /// bit.
    fn frame_bits(&self) -> usize {
        let parity = usize::from(self.ctl0 & ctl0::UCPEN != 0);
        let stops = if self.ctl0 & ctl0::UCSPB != 0 { 2 } else { 1 };
        1 + self.data_bits() + parity + stops
    }

    /// UCBRSx's modulation of bit `i` of a frame, which "wraps around after
    /// 8 bits but restarts with each new start bit". Section 15.3.9.1.
    fn m_brs(&self, i: usize) -> u64 {
        let brs = usize::from((self.mctl & mctl::UCBRS) >> 1);
        u64::from(UCBRS[brs] >> (i % 8) & 1)
    }

    /// UCBRFx's modulation of the `j`th BITCLK16 period of a bit, of which
    /// table 15-3 has 16.
    fn m_brf(&self, j: u64) -> u64 {
        let brf = usize::from((self.mctl & mctl::UCBRF) >> 4);
        if j < 16 { u64::from(UCBRF[brf] >> j & 1) } else { 0 }
    }

    /// Whether the oversampling mode is on, and the BRCLKs of a BITCLK16
    /// period before its modulation: UCBRx, or 1 where it bypasses the first
    /// stage. Section 15.3.9.2.
    fn oversampling(&self) -> Option<u64> {
        (self.mctl & mctl::UCOS16 != 0).then_some(u64::from(self.br.max(1)))
    }

    /// The BRCLKs from the start of a bit to the end of its `n`th BITCLK16
    /// period, in oversampling mode with `prescale`. Section 15.3.11.2.
    fn bitclk16s(&self, prescale: u64, n: u64) -> u64 {
        let modulated = self.br > 1;
        (0..n).map(|j| prescale + if modulated { self.m_brf(j) } else { 0 }).sum()
    }

    /// The BRCLKs that bit `i` of a frame lasts. Section 15.3.11.
    fn brclks(&self, i: usize) -> u64 {
        let m = self.m_brs(i);
        match self.oversampling() {
            None => u64::from(self.br) + m,
            Some(prescale) => self.bitclk16s(prescale, 16 + m),
        }
    }

    /// When the majority vote samples bit `i` of a frame, in half BRCLKs
    /// from its start: at N/2 and half a BRCLK either side in low-frequency
    /// mode, and a BITCLK16 apart in oversampling mode. Sections 15.3.9 and
    /// 15.3.12.
    fn samples(&self, i: usize) -> [u64; 3] {
        let m = self.m_brs(i);
        match self.oversampling() {
            None => {
                let middle = 2 * (u64::from(self.br) / 2 + m);
                [middle - 1, middle, middle + 1]
            }
            Some(prescale) => [7, 8, 9].map(|n| 2 * self.bitclk16s(prescale, n + m)),
        }
    }

    /// When each bit of a frame that starts at `start` starts.
    fn bit_starts(&self, clock: Tick, start: Time) -> Vec<Time> {
        let mut starts = vec![start];
        for i in 0..self.frame_bits() - 1 {
            let last = starts[i];
            starts.push(clock.nth_after(last, self.brclks(i)));
        }
        starts
    }

    /// The level that TXD is driven with: unknown in reset, the bit that
    /// goes out, high while the transmitter is idle, and none in SPI mode.
    fn drive(&self) -> Drive {
        match &self.sending {
            _ if !self.enabled() => Drive::Unknown,
            _ if self.sync() => Drive::HighZ,
            Some(sending) if !sending.bits[sending.bit] => Drive::Low,
            _ => Drive::High,
        }
    }

    /// What the receiver takes RXD from, while it may receive.
    fn rx(&self) -> Option<Rx> {
        match self.stat & stat::UCLISTEN {
            _ if !self.enabled() || self.sync() => None,
            0 => self.rxd.map(Rx::Pin),
            _ => Some(Rx::Txd(self.txd)),
        }
    }

    /// The net that the receiver takes RXD from, while it may receive.
    fn rx_net(&self) -> Option<NetId> {
        self.rx().map(Rx::net)
    }

    // ---- transmitter ----

    /// The time of the transmitter's next step: the next bit, or the
    /// character in UCAxTXBUF going to the shift register.
    fn next_tx(&self) -> Option<Time> {
        let clock = self.running()?;
        match (&self.sending, self.pending) {
            (Some(sending), _) => Some(clock.nth_after(sending.since, self.brclks(sending.bit))),
            (None, Some(written)) => Some(clock.nth_after(written, 1)),
            (None, None) => None,
        }
    }

    /// Take the transmitter's next step, at `time`.
    fn step_tx(&mut self, time: Time, cx: &mut BusCx) {
        if let Some(sending) = &mut self.sending {
            sending.bit += 1;
            sending.since = time;
            if sending.bit < sending.bits.len() {
                return;
            }
            self.sending = None;
        }
        if self.pending.is_some() {
            self.load(time, cx);
        }
    }

    /// Move the character in UCAxTXBUF to the shift register at `time`,
    /// which sets UCAxTXIFG. Sections 15.3.2, 15.3.3.4 and 15.3.8.
    fn load(&mut self, time: Time, cx: &mut BusCx) {
        let data = self.data_bits();
        let data = (0..data).map(|k| self.txbuf >> k & 1 != 0);
        let mut data: Vec<bool> = data.collect();
        if self.ctl0 & ctl0::UCMSB != 0 {
            data.reverse();
        }
        let mut bits = vec![false];
        bits.extend(&data);
        if self.ctl0 & ctl0::UCPEN != 0 {
            let odd = data.iter().filter(|&&bit| bit).count() % 2 == 1;
            let even = self.ctl0 & ctl0::UCPAR != 0;
            bits.push(odd == even);
        }
        bits.resize(self.frame_bits(), true);
        if self.ctl1 & ctl1::UCTXBRK != 0 {
            bits.fill(false);
            self.ctl1 &= !ctl1::UCTXBRK;
        }
        self.sending = Some(Sending { bits, bit: 0, since: time });
        self.pending = None;
        cx.shared_mut::<Shared>().sfr[IFG2] |= TX;
    }

    // ---- receiver ----

    /// The first change of RXD after the receiver last looked that matters
    /// to it while idle: a falling edge, or a change to a level it does not
    /// know. With the level before and after.
    fn next_change(&self, cx: &BusCx) -> Option<(Time, Level, Level)> {
        let after = (Bound::Excluded(self.seen), Bound::Unbounded);
        let mut changes = self.rx()?.changes_in(cx.nets, after);
        let change = changes.find(|change| {
            matches!((change.from, change.to), (Level::High, Level::Low))
                || matches!(change.to, Level::Floating | Level::Unknown | Level::Conflict)
        })?;
        Some((change.time, change.from, change.to))
    }

    /// The time of the receiver's next step: the start bit's vote, the end
    /// of the character, or the end of the deglitch time after a falling
    /// edge.
    fn next_rx(&self, cx: &BusCx) -> Option<Time> {
        let clock = self.clock.filter(|_| self.enabled() && !self.sync())?;
        if let Some(receiving) = self.receiving {
            let starts = self.bit_starts(clock, receiving.start);
            let i = if receiving.started { starts.len() - 1 } else { 0 };
            return Some(clock.halves_after(starts[i], self.samples(i)[2]));
        }
        match self.next_change(cx)? {
            (time, _, Level::Low) => Some(time + DEGLITCH.1),
            (time, _, _) => Some(time),
        }
    }

    /// Take the receiver's next step, at `time`.
    fn step_rx(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let clock = self.clock.expect("the receiver runs");
        let rx = self.rx().expect("the receiver runs");
        let net = rx.net();
        let Some(receiving) = self.receiving else {
            let Some((at, _, level)) = self.next_change(cx) else { return Ok(()) };
            self.seen = at;
            if self.stat & stat::UCLISTEN == 0
                && !cx.shared::<Shared>().inputs.contains(&format!("{}.RXD", self.name))
            {
                return Err(PeripheralFault::Unmodelled {
                    what: "a change at USCI's RXD pin while its port has not given it to USCI",
                });
            }
            if level != Level::Low {
                if let Some(finding) = Finding::unclear_input(level, net, at, BY) {
                    cx.report(finding);
                }
                return Ok(());
            }
            if self.smclk_off && self.line() == Some(Line::Smclk) {
                return Err(PeripheralFault::Unmodelled {
                    what: "USCI turning on SMCLK, which SCG1 stops, to receive",
                });
            }
            let next = rx.changes_in(cx.nets, (Bound::Excluded(at), Bound::Unbounded)).next();
            match next.map(|change| change.time) {
                Some(rise) if rise < at + DEGLITCH.0 => self.seen = rise,
                Some(rise) if rise < at + DEGLITCH.1 => {
                    cx.report(Finding::pulse_duration(net, at, BY));
                    self.seen = rise;
                }
                _ => {
                    let start = clock.at_or_after(at);
                    self.receiving = Some(Receiving { start, started: false });
                }
            }
            return Ok(());
        };
        let starts = self.bit_starts(clock, receiving.start);
        if !receiving.started {
            if self.vote(clock, starts[0], 0, cx) {
                self.receiving = None;
                self.seen = time;
            } else {
                self.receiving = Some(Receiving { started: true, ..receiving });
            }
            return Ok(());
        }
        let bits: Vec<bool> =
            starts.iter().enumerate().map(|(i, &start)| self.vote(clock, start, i, cx)).collect();
        self.receiving = None;
        self.seen = time;
        self.received(&bits, cx);
        Ok(())
    }

    /// The majority vote of the samples of bit `i` of a frame, which starts
    /// at `start`. A sample that has no level the receiver knows is a
    /// finding, and counts as low.
    fn vote(&self, clock: Tick, start: Time, i: usize, cx: &mut BusCx) -> bool {
        let rx = self.rx().expect("the receiver runs");
        let net = rx.net();
        let highs = self.samples(i).into_iter().filter(|&halves| {
            let time = clock.halves_after(start, halves);
            let level = rx.level_at(cx.nets, time);
            if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                cx.report(finding);
            }
            level == Level::High
        });
        highs.count() >= 2
    }

    /// See to a complete character whose bits, from the start bit, are
    /// `bits`. Sections 15.3.6 and 15.3.15.2.
    fn received(&mut self, bits: &[bool], cx: &mut BusCx) {
        let data_bits = self.data_bits();
        let mut data = bits[1..=data_bits].to_vec();
        if self.ctl0 & ctl0::UCMSB != 0 {
            data.reverse();
        }
        let byte = data.iter().rev().fold(0, |byte, &bit| byte << 1 | u8::from(bit));
        let parity = self.ctl0 & ctl0::UCPEN != 0;
        let stops = &bits[1 + data_bits + usize::from(parity)..];
        let framing = stops.contains(&false);
        let parity = parity && {
            let ones = bits[1..=data_bits + 1].iter().filter(|&&bit| bit).count();
            (ones % 2 == 1) == (self.ctl0 & ctl0::UCPAR != 0)
        };
        let brk = !bits[1..].contains(&true);
        if framing {
            self.stat |= stat::UCFE | stat::UCRXERR;
        }
        if parity {
            self.stat |= stat::UCPE | stat::UCRXERR;
        }
        if brk {
            self.stat |= stat::UCBRK;
        }
        let kept = match brk && self.ctl1 & ctl1::UCBRKIE != 0 {
            true => true,
            false => !(framing || parity) || self.ctl1 & ctl1::UCRXEIE != 0,
        };
        if !kept {
            return;
        }
        if self.unread {
            self.stat |= stat::UCOE | stat::UCRXERR;
        }
        self.rxbuf = byte;
        self.unread = true;
        cx.shared_mut::<Shared>().sfr[IFG2] |= RX;
    }

    /// Work the transmitter and the receiver out up to `cx`'s time, each
    /// step in turn.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.spi_on() {
            return self.with_spi(|spi, regs| spi.catch_up(regs, cx));
        }
        let to = cx.time();
        loop {
            let tx = self.next_tx().filter(|&time| time <= to);
            let rx = self.next_rx(cx).filter(|&time| time <= to);
            match (tx, rx) {
                (Some(tx), Some(rx)) if rx < tx => self.step_rx(rx, cx)?,
                (Some(tx), _) => self.step_tx(tx, cx),
                (None, Some(rx)) => self.step_rx(rx, cx)?,
                (None, None) => return Ok(()),
            }
        }
    }

    // ---- configuration ----

    /// Hold the module in reset, as setting UCSWRST does. Section 15.3.1.
    fn hold(&mut self, cx: &mut BusCx) {
        (self.pending, self.sending, self.receiving) = (None, None, None);
        (self.unread, self.clock) = (false, None);
        self.spi.stop();
        self.stat &= !(stat::UCRXERR | stat::UCBRK | stat::UCPE | stat::UCOE | stat::UCFE);
        self.abctl &= !TIMEOUTS;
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
                       while it held them reset, which SLAU144K section 15.3.1 does not settle",
            });
        }
        if self.sync() {
            return self.check_spi(cx);
        }
        if self.ctl0 & ctl0::UCMODE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "USCI_A's multiprocessor formats and automatic baud rate detection, \
                       UCMODEx not 0",
            });
        }
        let Some(line) = self.line() else {
            return Err(PeripheralFault::Unmodelled { what: "USCI counting UCLK" });
        };
        if self.oversampling().is_none() && self.br < 3 {
            return Err(PeripheralFault::Undefined {
                what: "a UCBRx below 3 in low-frequency mode, where SLAU144K section 15.3.9.1 \
                       gives at most a third of BRCLK",
            });
        }
        let shared = cx.shared::<Shared>();
        if let Some(clock) = shared.clocks.get(line) {
            if clock.phase > cx.time() {
                return Err(PeripheralFault::Unmodelled {
                    what: "USCI counting a clock whose crystal is starting",
                });
            }
            let bitclk = match self.oversampling() {
                None => clock.hz / u64::from(self.br),
                Some(prescale) => clock.hz / prescale / 16,
            };
            if bitclk > BITCLK_MAX {
                return Err(PeripheralFault::Undefined {
                    what: "a BITCLK above fmax,BITCLK, 2 MHz in SLAS735J",
                });
            }
        }
        Ok(())
    }

    /// Check what the registers set up for SPI mode, as UCSWRST is cleared.
    fn check_spi(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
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

    /// Release the module from reset, as clearing UCSWRST does, and have the
    /// basic clock module keep BRCLK.
    fn release(&mut self, cx: &mut BusCx) {
        let line = if self.sync() { self.spi_line() } else { self.line() };
        self.clock = line.and_then(|line| cx.shared::<Shared>().clocks.get(line));
        self.seen = cx.time();
        cx.shared_mut::<Shared>().clocks.count(&self.name, line);
        if self.sync() {
            let clock = self.clock;
            self.with_spi(|spi, regs| spi.start(regs, clock, cx));
        }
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

    fn write_ctl1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
                what: "a clear of UCOE by software, after which SLAU144K section 15.4.6 says it \
                       will not function correctly",
            });
        }
        self.stat = value & !stat::UCBUSY;
        Ok(())
    }

    fn write_txbuf(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
            self.with_spi(|spi, regs| spi.write_txbuf(regs, cx));
            return Ok(());
        }
        if self.ctl1 & ctl1::UCTXBRK != 0 && value != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a break of a character other than 0, which SLAU144K section 15.4.2 says \
                       must be written",
            });
        }
        if self.pending.is_some() {
            cx.report(Finding::busy(cx.time(), "a USCI's UART transmitter"));
        }
        // "The MSB of UCAxTXBUF is not used for 7-bit data and is reset."
        self.txbuf = if self.data_bits() == 7 { value & 0x7F } else { value };
        self.pending = Some(cx.time());
        cx.shared_mut::<Shared>().sfr[IFG2] &= !TX;
        Ok(())
    }

    /// A read of UCAxRXBUF, which clears UCAxRXIFG and the error flags.
    /// Section 15.4.7.
    fn read_rxbuf(&mut self, cx: &mut BusCx) -> u8 {
        if self.spi_on() {
            return self.with_spi(|spi, regs| spi.read_rxbuf(regs, cx));
        }
        self.stat &= !stat::CLEARED_BY_READ;
        self.unread = false;
        cx.shared_mut::<Shared>().sfr[IFG2] &= !RX;
        self.rxbuf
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
            Register::Rxbuf => self.read_rxbuf(cx),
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
            Register::Ctl1 => self.write_ctl1(value, cx)?,
            Register::Br0 => {
                let low = self.configure(self.br as u8, value)?;
                self.br = self.br & 0xFF00 | u16::from(low);
            }
            Register::Br1 => {
                let high = self.configure((self.br >> 8) as u8, value)?;
                self.br = self.br & 0x00FF | u16::from(high) << 8;
            }
            Register::Mctl => self.mctl = self.configure(self.mctl, value)?,
            Register::Stat => self.write_stat(value)?,
            Register::Rxbuf => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to UCAxRXBUF, which SLAU144K table 15-6 makes read-only",
                });
            }
            Register::Txbuf => self.write_txbuf(value, cx)?,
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
