//! The OTG_FS of the STM32U575 and the STM32U585, as a full-speed device, or as
//! a host of a full-speed or low-speed one: RM0456 rev 7 chapter 72.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the functions in `bus` take part in what happens on D+ and
//! D-, which are PA12 and PA11. `endpoint` has the endpoints, `host` the port
//! and the channels of host mode, and `fifo` the FIFOs. What it shares with the
//! USB of the smaller chips is in `full_speed`. The OTG_HS of the STM32U595 and
//! the STM32U5A5 is this model too: see [`hs`]. The sections are those of the
//! OTG_FS.
//!
//! The protocol runs on the 48 MHz clock that RCC selects with ICLKSEL, as that
//! of the [`usb`](crate::usb) does, and with the same limits. The registers and
//! the FIFOs are on HCLK.
//!
//! The pull-up on D+ attaches the device while PWRDWN of OTG_GCCFG is set, SDIS
//! of OTG_DCTL is clear and there is a session: VBUS on PA9, which VBDEN has
//! measured, or BVALOVAL in its place. A session starts with VBUS at 4.4 V and
//! ends below 0.8 V. These are the two thresholds that the manual has, for the
//! hysteresis that it mentions without values. A VBUS with no voltage known is
//! no session.
// TODO: measure on hardware where a session starts and ends.
//!
//! FHMOD of OTG_GUSBCFG, or the ID pin low, makes it a host, with pull-downs on
//! D+ and D-. The board gives VBUS, and firmware says with PPWR of OTG_HPRT
//! that it has. All twelve channels work, with every type of transfer, through
//! the two request queues, with suspend, resume and remote wakeup.
//!
//! # Choices
//!
//! Where the manual is silent, or says two things:
//!
//! - DAD of OTG_DCFG is the address at once, or with a control transfer going
//!   on, after its status stage. Section 72.16.5 has firmware write it before
//!   that stage, whose token still has the old address. A reset of the USB
//!   leaves DAD as it is. Firmware has to clear it, and a token before that is
//!   a fault.
//! - A SETUP and a reset of the USB leave EPENA set of a transfer that they
//!   end. Firmware may start the next one on top of it.
//! - EPDIS of an OUT endpoint works without the global OUT NAK too, which
//!   section 72.16.5 asks for first, as ST's HAL does without it.
//! - A timeout of an IN transaction sets TOC, by its description in section
//!   72.15.45, though section 72.16.5 has that "no timeout interrupt is
//!   generated".
//! - Of the receive FIFO, 10 words are kept for SETUP packets, as section
//!   72.16.5 has it in one place, and not the 13 of the other.
//! - STSPHST and STSPHSRX, for the start of a status stage, are never set.
//! - GSNPSID at 0x40 and the GHWCFG registers at 0x44 to 0x50, which the manual
//!   does not have, but firmware reads, have the values that TinyUSB lists for
//!   the OTG of the STM32F723 and the STM32L4P5, whose OTG_CID is the same
//!   0x3000. GDFIFOCFG at 0x5C and DEACHMSK at 0x83C read as 0 and ignore
//!   writes, as do the OTG_DIEPTXFx and OTG_DIEPINTx of endpoints that there
//!   are none of. ST's HAL and TinyUSB write them.
//! - USBAEP of OTG_DIEPCTL0 is "always set to 1", against the reset value 0.
//!
//! Of host mode:
//!
//! - A change of the mode empties the FIFOs and resets the registers of host
//!   mode, but for FSLSPCS of OTG_HCFG.
//! - Each write of CHENA asks for one IN. A NAK or an error uses it up, and the
//!   channel stays enabled for the next. Firmware such as ST's HAL writes CHENA
//!   again after each.
//! - After an OUT without an ACK, an IN with a STALL or babble, and the last
//!   packet of a transfer, the channel's other requests do nothing.
//! - An OUT channel, and that of a periodic IN with a PKTCNT of 0, disable
//!   themselves with XFRC. That of another IN stays enabled until firmware
//!   halts it, as section 72.16.4 asks for. CHH comes only from a halt.
//! - A halt gives CHH on a channel that is not enabled too, which ST's HAL
//!   waits for. It takes 1 µs from the front of its queue.
//! - The requests of the periodic queue go in their order, each in a frame of
//!   the parity of its ODDFRM. One that misses it sets FRMOR and IPXFR.
//! - FRIVL of OTG_HFIR is the length of a frame in clocks of 48 MHz, or of 6
//!   MHz with FSLSPCS at 10. A frame is 1 ms until firmware writes it after a
//!   reset of the port.
//! - FSLSPCS may change after the reset of the port, without the other one that
//!   section 72.16.2 asks for, as ST's HAL does without it.
//! - A disconnection sets DISCINT, and PENCHNG if the port was enabled, but not
//!   PCDET.
//! - OTG_HCINTMSKx ignores the bits that other chips have, and the OTG_HCSPLTx
//!   and OTG_HCDMAx of those, and the channels 12 to 15, read as 0 and ignore
//!   writes. ST's HAL and TinyUSB write them.
// TODO: measure these on hardware.
//!
//! # Findings
//!
//! - TRDT of OTG_GUSBCFG below the least of table 758 for HCLK, once for each
//!   reset of the USB. TRDT is 5 after a reset, which no HCLK allows.
//! - what the host does against USB 2.0, as for the USB, or in host mode what
//!   the device does
//! - a periodic channel with MCNT of OTG_HCCHARx at 0, which "yields undefined
//!   results". TinyUSB 0.18 has it so.
//! - PSUSP of OTG_HPRT set on a port that is not enabled, which has no effect.
//!   TinyUSB 0.18 does this too.
//! - the errata 2.25.2 and 2.25.3 of ES0499 rev 12, and on revision X 2.2.15.
//!   2.25.5, by which CIDSCHG is set after a reset, happens. Of 2.25.4 there is
//!   nothing, as MULTVALCHG is never set.
//!
//! # Not modelled, which is a fault
//!
//! - the protocols of OTG, HNP and SRP
//! - as a host, a low-speed device behind a hub, by LSDEV, more than one
//!   periodic transaction in a frame, by MCNT, and more than one packet in a
//!   periodic OUT. So the errata 2.25.1 and, for a host, 2.25.2 cannot happen.
//! - an overcurrent, which has no input here
//! - link power management, battery charging detection, the test modes and the
//!   partial resets of OTG_GRSTCTL
//! - an OUT to an endpoint whose NAK firmware cleared without EPENA. Section
//!   72.16.5 has EPENA cleared at the end of each transfer, and so needs it for
//!   the next. Embassy's driver did without until embassy-usb-synopsys-otg
//!   0.5.0, which says that only newer cores "clear EPENA after each transfer
//!   and NAK everything until it is set again". Which this is, is not known.
// TODO: measure on hardware.
//! - more than one isochronous packet in a transfer
//! - stopping its clock in RCC, and Stop 2 and Stop 3 mode, while it is
//!   attached or a host
//! - losing the RAM of the FIFOs in a Stop mode, by PRAMPDS of PWR_CR2, with
//!   something in it
//!
//! An access to a register of the mode that the OTG is not in sets MMIS and
//! does nothing else. The manual does not say what a read gives, which is 0.

use std::iter;

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::usb::packet::DataPid;

use crate::full_speed::host::PULL_DOWN;
use crate::full_speed::{KernelClock, Phy, Request, output_add};
use crate::gate::{self, Gate, Hold};
use crate::{Context, Description, Direction, Names, PeripheralDescription, Shared, crs};

mod bus;
mod dma;
mod endpoint;
mod fifo;
mod host;
pub mod hs;
mod registers;
#[cfg(test)]
mod tests;

use dma::Dma;
use endpoint::{B2BSTUP, Endpoint, STPKTRX, STUP, USBAEP, Way, XFRC};
use fifo::{Entry, Receive, Status, Transmit};
use host::Host;
use registers::{
    BVALOEN, BVALOVAL, CIDSCHG, DAD, DSPD, ENUMDNE, EOPF, ESUSP, FDMOD, FHMOD, IISOIXFR,
    INCOMPISOOUT, PFIVL, PHYLPC, PWRDWN, RSVD_DCFG, SDIS, SEDET, SOF, SRQINT, STPPCLK, TCTL, TRDT,
    USBRST, USBSUSP, VBDEN, VBVALOVAL, VBVALOVEN, WKUPINT,
};
pub use registers::{REGISTERS, reg};

/// Its signals on the pins, but for D+, D- and VBUS, which it has directly.
pub const SIGNALS: &[(&str, Direction)] =
    &[("ID", Direction::In), ("NOE", Direction::Out), ("SOF", Direction::Out)];

/// What the OTG_FS and the OTG_HS have different.
#[derive(Debug)]
struct Variant {
    /// It is the OTG_HS.
    is_hs: bool,
    /// The endpoints in each direction, and the channels of the host.
    endpoints: usize,
    channels: usize,
    /// The words of the RAM for the FIFOs.
    words: u32,
    /// DSPD of OTG_DCFG and ENUMSPD of OTG_DSTS for full speed.
    full_speed: u32,
    /// The reset values of OTG_GUSBCFG, OTG_GRXFSIZ, OTG_HPTXFSIZ and OTG_CID,
    /// and that of the flags in OTG_GINTSTS.
    gusbcfg: u32,
    grxfsiz: u32,
    hptxfsiz: u32,
    cid: u32,
    gintsts: u32,
    /// GSNPSID and GHWCFG1 to GHWCFG4.
    core: [u32; 5],
    /// The HCLK that it needs, in hertz, and what is wrong below that.
    least_hclk: u64,
    slow_hclk: &'static str,
    /// The last LPMS of a Stop mode that it may be attached in, and what is
    /// wrong beyond that.
    last_stop: u32,
    deep_stop: &'static str,
}

/// The OTG_FS: sections 72.2 and 72.15.
static FS: Variant = Variant {
    is_hs: false,
    endpoints: 6,
    channels: 12,
    // Section 72.2, "1.25 Kbytes".
    words: 320,
    full_speed: 0b11,
    gusbcfg: 0x1440,
    grxfsiz: 0x200,
    hptxfsiz: 0x0200_0400,
    cid: 0x3000,
    // ES0499 rev 12 section 2.25.5: "After a reset (from the RCC or from
    // OTG_GRSTCTL.CSRST), the OTG_GINTSTS.CIDSCHG interrupt is set
    // incorrectly."
    gintsts: CIDSCHG,
    core: [0x4F54_330A, 0, 0x229E_D520, 0x0200_D1E8, 0x17F0_8030],
    // Section 72.4.3: "the AHB frequency must be higher than 14.2 MHz".
    least_hclk: 14_200_000,
    slow_hclk: "the OTG with HCLK below 14.2 MHz",
    last_stop: 1,
    deep_stop: "Stop 2 or Stop 3 mode, in which the OTG has no function, while it is attached or \
                a host",
};

/// Sections 72.6.2 and 72.15.2: VBUS valid at 4.4 V, and the end of the session
/// below 0.8 V.
const VBUS_VALID: Voltage = Voltage::from_mv(4400);
const VBUS_ENDS: Voltage = Voltage::from_mv(800);

/// Section 72.6.2: "After counting 3 ms of USB idleness", and "3 ms later".
const EARLY: Time = Time::from_ms(3);

/// The clocks that a soft reset takes, "several" by section 72.15.5, and a
/// flush: "8 clocks (slowest of PHY or AHB clock)".
const RESET_CLOCKS: u64 = 3;
const FLUSH_CLOCKS: u64 = 8;

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// What the device is wired to.
#[derive(Clone, Copy)]
struct Wires {
    phy: Phy,
    /// Those of host mode, on D+ and D-.
    pull_downs: [DriverId; 2],
    /// The ID pin, which the transceiver pulls up.
    id: NetId,
    /// VBUS and its ground.
    vbus: [NetId; 2],
    /// SOF to the pins and TIM2, and that of the OTG_FS to the CRS.
    sof: [Option<DriverId>; 2],
}

/// How far the device is on its way to being suspended.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Quiet {
    #[default]
    Awake,
    Early,
    Suspended,
}

/// What the device knows of the bus.
#[derive(Clone, Copy, Debug, Default)]
struct BusState {
    quiet: Quiet,
    /// When there was last something on the bus.
    heard: Time,
    /// The host holds the reset.
    is_resetting: bool,
    /// The last reset has taken the bus to high speed.
    is_high: bool,
    /// Such a bus is at full speed again, as it is while it is suspended.
    is_reverted: bool,
    /// FNSOF, which at high speed has the number of the microframe in its last
    /// three bits.
    frame: u16,
    /// The number of the frame in the last SOF since the reset.
    sof: Option<u16>,
    /// When EOPF comes in this frame.
    period_end: Option<Time>,
    /// The SOFs so far, for the pulses of SOF.
    sofs: u32,
    /// The address that it answers to.
    address: u32,
    /// DAD is still from before a reset.
    is_address_stale: bool,
    /// A control transfer is between its SETUP and its status stage.
    is_in_control: bool,
    /// TRDT has been looked at since the last reset.
    is_turnaround_checked: bool,
    /// The endpoint of the transaction that is going on.
    busy: Option<(Way, usize)>,
}

/// The bits of OTG_GRSTCTL that read as set until something has passed.
#[derive(Clone, Copy, Debug, Default)]
struct Pending {
    bits: u32,
    /// The clocks it takes, and when it is over, once the clock runs.
    clocks: u64,
    end: Option<Time>,
}

/// The registers, and what is behind them.
#[derive(Clone)]
pub struct Regs {
    variant: &'static Variant,
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wires: Wires,
    clock: KernelClock,
    gotgctl: u32,
    gotgint: u32,
    gahbcfg: u32,
    gusbcfg: u32,
    /// The flags of OTG_GINTSTS that are kept.
    gintsts: u32,
    gintmsk: u32,
    gccfg: u32,
    cid: u32,
    dcfg: u32,
    /// SDIS, RWUSIG and POPRGDNE of OTG_DCTL.
    dctl: u32,
    diepmsk: u32,
    doepmsk: u32,
    daintmsk: u32,
    dvbus: [u32; 2],
    diepempmsk: u32,
    pcgcctl: u32,
    pending: Pending,
    ins: Vec<Endpoint>,
    outs: Vec<Endpoint>,
    receive: Receive,
    transmit: Vec<Transmit>,
    /// GINSTS and GONSTS of OTG_DCTL.
    naks_in: bool,
    naks_out: bool,
    /// The application has read that the global OUT NAK is in effect.
    is_out_nak_read: bool,
    /// A setup stage is over with the next token.
    setup_ends: bool,
    /// The OUT of the control transfer is its status stage.
    is_status_out: bool,
    /// VBUS has been above 4.4 V, and not below 0.8 V since.
    vbus: bool,
    session: bool,
    is_attached: bool,
    bus: BusState,
    dma: Dma,
    host: Host,
    /// It is a host with power.
    hosts: bool,
    /// The endpoint whose packet lacks its last word: see erratum 2.25.2.
    lacks_word: Option<usize>,
    /// [`U5::pram_losses`](crate::u5::U5::pram_losses) as it saw it last.
    losses: u32,
    request: Request,
}

/// Add the OTG_FS.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let sof = ["OTG_FS_SOF", crs::SOF].map(|signal| Some(output_add(signal, Drive::Low, cx).1));
    let phy = Phy::add("OTG_FS_NOE", cx);
    add_as(&FS, phy, sof, "OTG_FS_ID", description, cx);
}

/// Add the OTG that `variant` is, with `phy` and the drivers of its SOF.
fn add_as(
    variant: &'static Variant,
    phy: Phy,
    sof: [Option<DriverId>; 2],
    id: &str,
    description: &PeripheralDescription,
    cx: &mut Context,
) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the OTG has one interrupt") };
    let gnd = cx.sim.rails(cx.sim.component()).expect("a chip is built on its rails").gnd;
    let vbus = cx.pin("PA9");
    for volts in [VBUS_VALID, VBUS_ENDS] {
        // They wake the task that follows VBUS.
        let _: InputId = cx.sim.crossing_add(vbus, gnd, volts);
    }
    let pull_downs = [phy.pins.dp, phy.pins.dm].map(|net| cx.sim.driver_add(net, PULL_DOWN));
    let wires = Wires { phy, pull_downs, id: cx.signal(id), vbus: [vbus, gnd], sof };
    let regs = Regs {
        variant,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wires,
        clock: KernelClock::add(description, &phy, cx),
        gotgctl: 0,
        gotgint: 0,
        gahbcfg: 0,
        gusbcfg: variant.gusbcfg,
        gintsts: variant.gintsts,
        gintmsk: 0,
        gccfg: 0,
        cid: variant.cid,
        dcfg: RSVD_DCFG,
        dctl: SDIS,
        diepmsk: 0,
        doepmsk: 0,
        daintmsk: 0,
        dvbus: [0x17D7, 0x5B8],
        diepempmsk: 0,
        pcgcctl: registers::PCGCCTL_RESET,
        pending: Pending::default(),
        ins: vec![Endpoint::default(); variant.endpoints],
        outs: vec![Endpoint::default(); variant.endpoints],
        receive: Receive::new(variant.grxfsiz),
        transmit: fifo::transmits(variant.endpoints),
        naks_in: false,
        naks_out: false,
        is_out_nak_read: false,
        setup_ends: false,
        is_status_out: false,
        vbus: false,
        session: false,
        is_attached: false,
        bus: BusState::default(),
        dma: Dma::default(),
        host: Host::new(variant, 0),
        hosts: false,
        lacks_word: None,
        losses: 0,
        request: Request::default(),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, bus::behaviour));
}

impl Regs {
    // ---- the clock ----

    /// Whether the transceiver has its clock: RCC's, and not stopped by
    /// STPPCLK.
    fn is_clocked(&self) -> bool {
        self.clock.runs && self.pcgcctl & STPPCLK == 0
    }

    /// The clock of the transceiver, which the host counts frames with. That of
    /// the OTG_HS is at 48 MHz with PHYLPC, by section 73.14.4, but for a bus
    /// at high speed, and else at the frequency that OTG_HFIR resets to a
    /// millisecond of.
    fn phy_hz(&self) -> u64 {
        let is_fast =
            self.variant.is_hs && (self.gusbcfg & PHYLPC == 0 || self.host.port.is_fast());
        if is_fast { hs::UTMI_HZ } else { crate::full_speed::CLOCK_HZ }
    }

    /// Whether the transceiver is on, which for that of the OTG_HS is SYSCFG's
    /// and not a register's here.
    fn is_powered(&self) -> bool {
        self.variant.is_hs || self.gccfg & PWRDWN != 0
    }

    fn clock_follow(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.clock.follow(&self.wires.phy, cx)
    }

    /// Have `bits` of OTG_GRSTCTL read as set for `clocks`.
    fn pend(&mut self, bits: u32, clocks: u64, cx: &BusCx) {
        self.pending.bits |= bits;
        (self.pending.clocks, self.pending.end) = (self.pending.clocks.max(clocks), None);
        self.pending_follow(cx);
    }

    /// Clear those bits once they have had their clocks. Without the clock they
    /// stay.
    fn pending_follow(&mut self, cx: &BusCx) {
        if self.pending.bits == 0 || !self.is_clocked() {
            return;
        }
        let hclk = cx.shared::<Shared>().clocks.hclk();
        let slower = hclk.min(self.phy_hz());
        let span = Time::from_ps(1_000_000_000_000u64.div_ceil(slower) * self.pending.clocks);
        let end = *self.pending.end.get_or_insert(cx.time() + span);
        if cx.time() >= end {
            self.pending = Pending::default();
        }
    }

    // ---- the device on the bus ----

    /// Take VBUS as it is now.
    fn vbus_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let [vbus, gnd] = self.wires.vbus;
        let least = if self.vbus { VBUS_ENDS } else { VBUS_VALID };
        self.vbus = self.gccfg & VBDEN != 0 && cx.nets.crossing(vbus, gnd, least) == Level::High;
        self.attach(cx)
    }

    /// Be a device or a host on the bus, or neither, as the registers and VBUS
    /// now say.
    fn attach(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // Let go of the other first.
        if self.host.is_on {
            self.device_follow(cx)?;
            self.host_follow(cx)
        } else {
            self.host_follow(cx)?;
            self.device_follow(cx)
        }
    }

    /// Start or end the session, and attach the device or detach it.
    fn device_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let session = if self.host.is_on {
            false
        } else if self.gotgctl & BVALOEN != 0 {
            self.gotgctl & BVALOVAL != 0
        } else if self.gccfg & VBVALOVEN != 0 {
            self.gccfg & VBVALOVAL != 0
        } else {
            self.vbus
        };
        if std::mem::replace(&mut self.session, session) != session && !self.host.is_on {
            if session {
                self.gintsts |= SRQINT;
            } else {
                self.gotgint |= SEDET;
            }
        }
        let is_attached = self.is_powered() && session && self.dctl & SDIS == 0;
        if std::mem::replace(&mut self.is_attached, is_attached) == is_attached {
            return Ok(());
        }
        let frame = self.bus.frame;
        self.bus = BusState { heard: cx.time(), frame, ..BusState::default() };
        self.bus.address = (self.dcfg & DAD) >> DAD.trailing_zeros();
        if is_attached {
            self.clock_follow(cx).or_else(undefined)?;
            self.wires.phy.supply_check(cx)?;
            if self.pcgcctl & STPPCLK != 0 {
                return undefined("the OTG attached with STPPCLK of OTG_PCGCCTL set");
            }
            let speed = self.dcfg & DSPD;
            if speed != self.variant.full_speed && !self.is_high_speed_capable() {
                return undefined("the OTG attached with a reserved DSPD of OTG_DCFG");
            }
        }
        cx.drive(self.wires.phy.pull_up, if is_attached { Drive::PullUp } else { Drive::HighZ });
        let hold = match is_attached {
            true => Hold::Unstoppable("stopping the clock of the OTG while it is attached"),
            false => Hold::Idle,
        };
        gate::hold_tell(self.gate, hold, cx);
        Ok(())
    }

    /// Whether firmware has it ask the host for high speed: section 73.14.38 of
    /// DSPD.
    fn is_high_speed_capable(&self) -> bool {
        self.variant.is_hs && self.dcfg & DSPD == 0
    }

    /// Whether the bus is at high speed now.
    fn is_at_high_speed(&self) -> bool {
        self.bus.is_high && !self.bus.is_reverted
    }

    /// Whether the ID pin says that it is the host.
    fn is_cable_host(&self, cx: &BusCx) -> bool {
        cx.nets.level(self.wires.id) == Level::Low
    }

    fn ahb_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().clocks.hclk() < self.variant.least_hclk {
            return undefined(self.variant.slow_hclk);
        }
        Ok(())
    }

    /// Check what the device needs to answer the host.
    fn answer_check(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.wires.phy.answer_check(cx)?;
        self.ahb_check(cx)?;
        let hclk = cx.shared::<Shared>().clocks.hclk();
        if !std::mem::replace(&mut self.bus.is_turnaround_checked, true) {
            let turnaround = (self.gusbcfg & TRDT) >> TRDT.trailing_zeros();
            let (least, by) = match self.variant.is_hs {
                true => (hs::LEAST_TRDT, hs::LOW_TRDT),
                false => (
                    turnaround_least(hclk),
                    "TRDT of OTG_GUSBCFG below the least for HCLK (RM0456 rev 7 table 758)",
                ),
            };
            if turnaround < least {
                cx.report(Finding::undefined_register(cx.time(), by));
            }
        }
        Ok(())
    }

    // ---- events ----

    /// The host resets the USB, from now on.
    fn usb_reset(&mut self) {
        self.gintsts |= USBRST;
        let frame = self.bus.frame;
        let is_address_stale = self.dcfg & DAD != 0;
        self.bus = BusState { is_resetting: true, frame, is_address_stale, ..BusState::default() };
        for endpoint in self.ins.iter_mut().chain(&mut self.outs) {
            endpoint.config &= !USBAEP;
            endpoint.is_stale = endpoint.is_enabled;
        }
        (self.setup_ends, self.is_status_out) = (false, false);
    }

    /// The reset is over at `now`, or the host's chirps in it, which `is_high`
    /// says.
    fn reset_end(&mut self, is_high: bool, now: Time) {
        self.gintsts |= ENUMDNE;
        (self.bus.is_resetting, self.bus.is_high, self.bus.heard) = (false, is_high, now);
    }

    /// There is something on the bus at `now`.
    fn heard(&mut self, now: Time) {
        (self.bus.heard, self.bus.quiet) = (now, Quiet::Awake);
    }

    /// The bus has been idle for 3 ms more.
    fn quiet(&mut self) {
        let (next, flag) = match self.bus.quiet {
            Quiet::Awake => (Quiet::Early, ESUSP),
            Quiet::Early | Quiet::Suspended => (Quiet::Suspended, USBSUSP),
        };
        self.bus.quiet = next;
        self.gintsts |= flag;
    }

    /// When that is, if the bus stays idle.
    fn quiet_due(&self) -> Option<Time> {
        let span = match self.bus.quiet {
            Quiet::Awake => EARLY,
            Quiet::Early => EARLY * 2,
            Quiet::Suspended => return None,
        };
        let may_be = self.is_attached && !self.bus.is_resetting && self.dctl & TCTL == 0;
        may_be.then_some(self.bus.heard + span)
    }

    fn is_suspended(&self) -> bool {
        self.bus.quiet == Quiet::Suspended
    }

    /// Something is on the bus at `now`, while the device is suspended.
    fn wake(&mut self, now: Time) {
        self.gintsts |= WKUPINT;
        self.heard(now);
    }

    fn start_of_frame(&mut self, number: u16, now: Time) {
        self.gintsts |= SOF;
        // "The start-of-frame packets of the eight microframes in a frame have
        // the same number" (USB 2.0 section 8.4.3.1).
        self.bus.frame = match self.bus.sof.replace(number) {
            _ if !self.bus.is_high => number,
            Some(last) if last == number => number << 3 | (self.bus.frame + 1) & 0b111,
            _ => number << 3,
        };
        self.bus.sofs = self.bus.sofs.wrapping_add(1);
        // In shares of 5%, from 80%.
        let share = 16 + u64::from((self.dcfg & PFIVL) >> PFIVL.trailing_zeros());
        let step = Time::from_ns(if self.bus.is_high { 6_250 } else { 50_000 });
        self.bus.period_end = Some(now + step * share);
    }

    /// The end of the time for periodic transactions in this frame.
    fn period_end(&mut self) {
        self.bus.period_end = None;
        self.gintsts |= EOPF;
        let number = self.bus.frame;
        let is_open = |endpoint: &Endpoint| {
            endpoint.is_isochronous() && endpoint.is_enabled && endpoint.is_for_frame(number)
        };
        if self.ins.iter().any(is_open) {
            self.gintsts |= IISOIXFR;
        }
        if self.outs.iter().any(is_open) {
            self.gintsts |= INCOMPISOOUT;
        }
    }

    /// The endpoint for a token to `address` and `number`, if the device has it
    /// active.
    fn endpoint_at(
        &self,
        (address, number): (u8, u8),
        way: Way,
    ) -> Result<Option<usize>, PeripheralFault> {
        let n = usize::from(number);
        if self.bus.is_address_stale {
            return undefined("a token to the OTG with DAD of OTG_DCFG as before the reset");
        }
        if u32::from(address) != self.bus.address || n >= self.variant.endpoints {
            return Ok(None);
        }
        let endpoint = match way {
            Way::In => &self.ins[n],
            Way::Out => &self.outs[n],
        };
        Ok((n == 0 || endpoint.config & USBAEP != 0).then_some(n))
    }

    /// Take a SETUP with `request`, if there is space for it.
    fn set_up(&mut self, request: &[u8]) -> bool {
        if !self.receive.has_space(request.len(), true) {
            return false;
        }
        let data = request.to_vec();
        let frame = self.bus.frame;
        self.receive.push(Entry { frame, data, ..Entry::of(Status::Setup, 0) });
        for endpoint in [&mut self.ins[0], &mut self.outs[0]] {
            (endpoint.naks, endpoint.stalls, endpoint.odd) = (true, false, true);
            endpoint.is_stale = endpoint.is_enabled;
        }
        if self.variant.is_hs && self.outs[0].count == 0 {
            // "the core has received more than three back-to-back SETUP
            // packets", section 73.14.55, which STUPCNT has room for.
            self.outs[0].flags |= B2BSTUP;
        }
        self.outs[0].count = self.outs[0].count.saturating_sub(1);
        self.setup_ends = true;
        // With data to the host, what the host sends is the status.
        self.is_status_out = request[0] & 0x80 != 0;
        self.bus.is_in_control = true;
        true
    }

    /// The data or status stage starts after a SETUP, if it has not yet.
    fn setup_end(&mut self) {
        if std::mem::take(&mut self.setup_ends) {
            self.receive.push(Entry::of(Status::SetupDone, 0));
        }
    }

    /// The status stage of a control transfer is over.
    fn control_end(&mut self) {
        self.bus.is_in_control = false;
        self.bus.address = (self.dcfg & DAD) >> DAD.trailing_zeros();
    }

    /// Put a packet of OUT endpoint `n` in the receive FIFO.
    fn store(&mut self, n: usize, pid: DataPid, data: Vec<u8>) -> Result<(), PeripheralFault> {
        let endpoint = &mut self.outs[n];
        let count = data.len() as u32;
        let Some(room) = endpoint.room.checked_sub(count) else {
            return undefined("more data for an endpoint of the OTG than its XFRSIZ");
        };
        endpoint.room = room;
        endpoint.packets -= 1;
        let is_last = endpoint.packets == 0 || count < endpoint.most(n);
        endpoint.naks |= is_last;
        let frame = self.bus.frame;
        endpoint.part_in = (endpoint.is_isochronous() && !is_last).then_some(frame);
        self.receive.push(Entry { pid, frame, data, ..Entry::of(Status::Data, n) });
        if is_last {
            self.receive.push(Entry::of(Status::DataDone, n));
        }
        Ok(())
    }

    /// The packet of IN endpoint `n` has got to the host.
    fn sent(&mut self, n: usize) {
        let endpoint = &mut self.ins[n];
        endpoint.sends_empty = false;
        self.transmit[endpoint.fifo()].take();
        endpoint.packets -= 1;
        endpoint.part_in = endpoint.is_isochronous().then_some(self.bus.frame);
        if endpoint.packets == 0 {
            endpoint.finish(XFRC);
        }
    }

    /// Report erratum 2.25.3 of ES0499 rev 12, for a packet to send from IN
    /// endpoint `n` that `is_empty`.
    fn empty_check(&self, n: usize, is_empty: bool, cx: &mut BusCx) {
        const WITHIN: u64 = 2;
        if !self.variant.is_hs && is_empty && cx.cycle <= self.ins[n].enabled_at + WITHIN {
            let by = "an empty packet of the OTG enabled within two cycles of the end of the \
                      token, in whose place other data may go (ES0499 rev 12 section 2.25.3)";
            cx.report(Finding::erratum(cx.time(), by));
        }
    }

    /// A transaction is over, which an EPDIS may have waited for.
    fn transaction_end(&mut self) {
        let Some((way, n)) = self.bus.busy.take() else { return };
        let endpoint = match way {
            Way::In => &mut self.ins[n],
            Way::Out => &mut self.outs[n],
        };
        if endpoint.is_disabling {
            endpoint.finish(endpoint::EPDISD);
        }
    }

    /// Do what reading the first status word of the receive FIFO does.
    fn status_pop(&mut self) -> Result<u32, PeripheralFault> {
        // Section 72.15.10: "The core ignores the receive status pop/read when
        // the receive FIFO is empty and returns a value of 0x0000 0000."
        let Some(entry) = self.receive.pop()? else { return Ok(0) };
        if self.host.is_on {
            self.host_status_popped(&entry);
            return Ok(entry.word());
        }
        let is_dma = self.has_dma();
        let endpoint = &mut self.outs[entry.endpoint];
        match entry.status {
            Status::GlobalNak => self.is_out_nak_read = self.naks_out,
            Status::DataDone => endpoint.finish(XFRC),
            Status::SetupDone => {
                endpoint.flags |= STUP;
                endpoint.is_enabled &= !endpoint.is_stale;
                if is_dma {
                    // Section 73.14.55: "the OTG_HS closes the buffer and
                    // disables the corresponding endpoint after SETUP_COMPLETE
                    // status is seen in the Rx FIFO".
                    (endpoint.is_enabled, endpoint.is_stale) = (false, false);
                    endpoint.flags |= STPKTRX;
                }
            }
            Status::Data if entry.data.is_empty() => Regs::packet_read(endpoint, &entry),
            Status::Data | Status::Setup | Status::ToggleError | Status::Halted => {}
        }
        Ok(entry.word())
    }

    /// The application has read a packet of data of `endpoint`.
    fn packet_read(endpoint: &mut Endpoint, entry: &Entry) {
        endpoint.bytes = endpoint.bytes.saturating_sub(entry.data.len() as u32);
        if endpoint.is_isochronous() {
            endpoint.count = fifo::pid_code(entry.pid);
        }
    }

    /// Read a word of the receive FIFO.
    fn data_read(&mut self) -> Result<u32, PeripheralFault> {
        let (word, entry) = self.receive.read()?;
        if let Some(entry) = entry.filter(|entry| entry.status == Status::Data) {
            match self.host.is_on {
                true => self.host_packet_read(&entry),
                false => Regs::packet_read(&mut self.outs[entry.endpoint], &entry),
            }
        }
        Ok(word)
    }

    /// Write a word to the transmit FIFO of IN endpoint `n`.
    fn data_write(&mut self, n: usize, word: u32) -> Result<(), PeripheralFault> {
        let Some(endpoint) = self.ins.get_mut(n).filter(|endpoint| endpoint.is_enabled) else {
            return undefined("a write to the FIFO of an endpoint of the OTG without EPENA");
        };
        if endpoint.bytes == 0 {
            return undefined("more data to an endpoint of the OTG than its XFRSIZ");
        }
        let size = endpoint.most(n).min(endpoint.bytes);
        let lacks = self.transmit[endpoint.fifo()].push(word, size as usize)?;
        if lacks == 0 {
            endpoint.bytes -= size;
        }
        // Of a packet that is not the last.
        self.lacks_word = (lacks == 1 && endpoint.bytes > size).then_some(n);
        Ok(())
    }

    /// Lose the FIFOs, if a Stop mode has had PWR switch off their RAM.
    fn memory_follow(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let losses = cx.shared::<Shared>().u5.pram_losses;
        if std::mem::replace(&mut self.losses, losses) != losses {
            let sends = !self.transmit.iter().all(Transmit::is_empty) || !self.host.is_empty();
            let is_empty = self.receive.is_empty() && !sends;
            if !is_empty {
                return unmodelled(
                    "the OTG with data in its FIFOs, whose RAM PRAMPDS had switched off in Stop",
                );
            }
        }
        Ok(())
    }

    // ---- the interrupt ----

    /// Change something at `cycle`: a flag requests the interrupt from the next
    /// on.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        self.request.note(before, self.interrupts_now(), cycle);
        result
    }

    /// Check an access, and return its offset.
    fn access_check(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return unmodelled("the OTG with its clock disabled in RCC_AHB2ENR1");
        }
        if size != Size::Word {
            return unmodelled("an access to the OTG that is not of a word");
        }
        self.memory_follow(cx)?;
        // Without its clock it is at fault only once it is attached.
        let _ = self.clock_follow(cx);
        self.pending_follow(cx);
        // The ID pin may have been low from the start, and without the clock no
        // task follows it.
        let is_free = self.gusbcfg & (FHMOD | FDMOD) == 0 && self.host.mode_due.is_none();
        if is_free && self.is_cable_host(cx) != self.host.is_on {
            self.mode_follow(false, cx)?;
        }
        let offset = addr - self.base;
        self.interleaving_check(offset, cx);
        Ok(offset)
    }

    /// Report erratum 2.25.2 of ES0499 rev 12, by which the data is corrupted
    /// "if the application accesses a CSR register of a different endpoint
    /// between the CSR accesses for the last two 32-bit pushes".
    fn interleaving_check(&mut self, offset: u32, cx: &mut BusCx) {
        let Some(n) = self.lacks_word.filter(|_| !self.variant.is_hs) else { return };
        let is_endpoints = (reg::DIEPCTL0..0xD00).contains(&offset);
        if is_endpoints && registers::endpoint_register(offset).1 != n {
            self.lacks_word = None;
            let by = "a register of another endpoint of the OTG accessed before the last word \
                      of a packet is in the FIFO (ES0499 rev 12 section 2.25.2)";
            cx.report(Finding::erratum(cx.time(), by));
        }
    }
}

/// The least TRDT for an HCLK in hertz: table 758.
fn turnaround_least(hclk: u64) -> u32 {
    const STEPS: [u64; 9] = [
        15_000_000, 16_000_000, 17_200_000, 18_500_000, 20_000_000, 21_800_000, 24_000_000,
        27_500_000, 32_000_000,
    ];
    iter::zip(STEPS, (0x7..=0xF).rev())
        .find(|&(below, _)| hclk < below)
        .map_or(6, |(_, least)| least)
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        self.noting(cx.cycle, |regs| regs.register_read(offset, cx))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx))
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = self.request.at(cycle, self.interrupts_now(), self.clock.runs);
        if requests { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        // Standby and Shutdown reset it.
        let stops = mode.is_some() && shared.standby.is_none();
        if stops && (self.is_attached || self.hosts) {
            if shared.lpms > self.variant.last_stop {
                return unmodelled(self.variant.deep_stop);
            }
            if self.is_attached && self.pcgcctl & STPPCLK == 0 || self.host_needs_clock() {
                return undefined(
                    "Stop mode with the OTG on a bus and STPPCLK of OTG_PCGCCTL clear",
                );
            }
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clock.stop(cx);
        *self = Regs { losses: self.losses, ..initial.clone() };
        Ok(())
    }
}
