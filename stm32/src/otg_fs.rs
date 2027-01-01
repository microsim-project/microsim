//! The OTG_FS of the STM32U575 and the STM32U585, as a full-speed device:
//! RM0456 rev 7 chapter 72.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the functions in `bus` take part in what happens on D+ and
//! D-, which are PA12 and PA11. `endpoint` has the endpoints, and `fifo` the
//! FIFOs. What it shares with the USB of the smaller chips is in `full_speed`.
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
//!   the OTG_FS of the STM32F723 and the STM32L4P5, whose OTG_CID is the same
//!   0x3000. GDFIFOCFG at 0x5C and DEACHMSK at 0x83C read as 0 and ignore
//!   writes, as do the OTG_DIEPTXFx and OTG_DIEPINTx of endpoints that there
//!   are none of. ST's HAL and TinyUSB write them.
//! - USBAEP of OTG_DIEPCTL0 is "always set to 1", against the reset value 0.
// TODO: measure these on hardware.
//!
//! # Findings
//!
//! - TRDT of OTG_GUSBCFG below the least of table 758 for HCLK, once for each
//!   reset of the USB. TRDT is 5 after a reset, which no HCLK allows.
//! - what the host does against USB 2.0, as for the USB
//! - the errata 2.25.2 and 2.25.3 of ES0499 rev 12, and on revision X 2.2.15.
//!   2.25.5, by which CIDSCHG is set after a reset, happens. Of 2.25.4 there is
//!   nothing, as MULTVALCHG is never set.
//!
//! # Not modelled, which is a fault
//!
//! - host mode, by FHMOD or with OTG_FS_ID low, and the protocols of OTG, HNP
//!   and SRP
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
//!   attached
//! - losing the RAM of the FIFOs in a Stop mode, by PRAMPDS of PWR_CR2, with
//!   something in it
//!
//! The registers of host mode are in another mode than the OTG_FS, so an access
//! sets MMIS and does nothing else.

use std::iter;

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};

use crate::full_speed::{KernelClock, Phy, Request, output_add};
use crate::gate::{self, Gate, Hold};
use crate::{Context, Description, Direction, Names, PeripheralDescription, Shared, crs};

mod bus;
mod endpoint;
mod fifo;
mod registers;
#[cfg(test)]
mod tests;

use endpoint::{Endpoint, STUP, USBAEP, Way, XFRC};
use fifo::{Entry, Receive, Status, Transmit};
use registers::{
    BVALOEN, BVALOVAL, CIDSCHG, DAD, ENUMDNE, EOPF, ESUSP, FDMOD, IISOIXFR, INCOMPISOOUT, PFIVL,
    PWRDWN, RSVD_DCFG, SDIS, SEDET, SOF, SRQINT, STPPCLK, TRDT, USBRST, USBSUSP, VBDEN, WKUPINT,
};
pub use registers::{REGISTERS, reg};

/// Its signals on the pins, but for D+, D- and VBUS, which it has directly.
pub const SIGNALS: &[(&str, Direction)] =
    &[("ID", Direction::In), ("NOE", Direction::Out), ("SOF", Direction::Out)];

/// The endpoints in each direction: section 72.2.
const ENDPOINTS: usize = 6;

/// Sections 72.6.2 and 72.15.2: VBUS valid at 4.4 V, and the end of the session
/// below 0.8 V.
const VBUS_VALID: Voltage = Voltage::from_mv(4400);
const VBUS_ENDS: Voltage = Voltage::from_mv(800);

/// Section 72.4.3: "the AHB frequency must be higher than 14.2 MHz".
const LEAST_HCLK: u64 = 14_200_000;

/// Section 72.6.2: "After counting 3 ms of USB idleness", and "3 ms later".
const EARLY: Time = Time::from_ms(3);

/// The clocks that a soft reset takes, "several" by section 72.15.5, and a
/// flush: "8 clocks (slowest of PHY or AHB clock)".
const RESET_CLOCKS: u64 = 3;
const FLUSH_CLOCKS: u64 = 8;

/// What is refused, in more than one place.
const HOST: &str = "host mode of the OTG_FS";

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
    /// OTG_FS_ID, which the transceiver pulls up.
    id: NetId,
    /// VBUS and its ground.
    vbus: [NetId; 2],
    /// OTG_FS_SOF to the pins, and what the CRS and TIM2 have of it.
    sof: [DriverId; 2],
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
    /// FNSOF.
    frame: u16,
    /// When EOPF comes in this frame.
    period_end: Option<Time>,
    /// The SOFs so far, for the pulses of OTG_FS_SOF.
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
    ins: [Endpoint; ENDPOINTS],
    outs: [Endpoint; ENDPOINTS],
    receive: Receive,
    transmit: [Transmit; ENDPOINTS],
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
    /// The endpoint whose packet lacks its last word: see erratum 2.25.2.
    lacks_word: Option<usize>,
    /// [`U5::pram_losses`](crate::u5::U5::pram_losses) as it saw it last.
    losses: u32,
    request: Request,
}

/// Add the OTG_FS.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the OTG_FS has one interrupt") };
    let gnd = cx.sim.rails(cx.sim.component()).expect("a chip is built on its rails").gnd;
    let vbus = cx.pin("PA9");
    for volts in [VBUS_VALID, VBUS_ENDS] {
        // They wake the task that follows VBUS.
        let _: InputId = cx.sim.crossing_add(vbus, gnd, volts);
    }
    let sof = ["OTG_FS_SOF", crs::SOF].map(|signal| output_add(signal, Drive::Low, cx).1);
    let phy = Phy::add("OTG_FS_NOE", cx);
    let wires = Wires { phy, id: cx.signal("OTG_FS_ID"), vbus: [vbus, gnd], sof };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wires,
        clock: KernelClock::add(description, cx),
        gotgctl: 0,
        gotgint: 0,
        gahbcfg: 0,
        gusbcfg: registers::GUSBCFG_RESET,
        // ES0499 rev 12 section 2.25.5: "After a reset (from the RCC or from
        // OTG_GRSTCTL.CSRST), the OTG_GINTSTS.CIDSCHG interrupt is set
        // incorrectly."
        gintsts: CIDSCHG,
        gintmsk: 0,
        gccfg: 0,
        cid: 0x3000,
        dcfg: RSVD_DCFG,
        dctl: SDIS,
        diepmsk: 0,
        doepmsk: 0,
        daintmsk: 0,
        dvbus: [0x17D7, 0x5B8],
        diepempmsk: 0,
        pcgcctl: registers::PCGCCTL_RESET,
        pending: Pending::default(),
        ins: [Endpoint::default(); ENDPOINTS],
        outs: [Endpoint::default(); ENDPOINTS],
        receive: Receive::new(),
        transmit: std::array::from_fn(|n| Transmit::new(n as u32)),
        naks_in: false,
        naks_out: false,
        is_out_nak_read: false,
        setup_ends: false,
        is_status_out: false,
        vbus: false,
        session: false,
        is_attached: false,
        bus: BusState::default(),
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
        let slower = hclk.min(crate::full_speed::CLOCK_HZ);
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

    /// Start or end the session, and attach the device or detach it, as the
    /// registers and VBUS now say.
    fn attach(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let session = match self.gotgctl & BVALOEN {
            0 => self.vbus,
            _ => self.gotgctl & BVALOVAL != 0,
        };
        if std::mem::replace(&mut self.session, session) != session {
            if session {
                self.gintsts |= SRQINT;
            } else {
                self.gotgint |= SEDET;
            }
        }
        let is_powered = self.gccfg & PWRDWN != 0;
        if is_powered && self.gusbcfg & FDMOD == 0 && self.is_host(cx) {
            return unmodelled("host mode of the OTG_FS (OTG_FS_ID low without FDMOD)");
        }
        let is_attached = is_powered && session && self.dctl & SDIS == 0;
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
                return undefined("the OTG_FS attached with STPPCLK of OTG_PCGCCTL set");
            }
            if self.dcfg & 0b11 != 0b11 {
                return undefined("the OTG_FS attached without DSPD of OTG_DCFG at full speed");
            }
        }
        cx.drive(self.wires.phy.pull_up, if is_attached { Drive::PullUp } else { Drive::HighZ });
        let hold = match is_attached {
            true => Hold::Unstoppable("stopping the clock of the OTG_FS while it is attached"),
            false => Hold::Idle,
        };
        gate::hold_tell(self.gate, hold, cx);
        Ok(())
    }

    /// Whether OTG_FS_ID says that it is the host.
    fn is_host(&self, cx: &BusCx) -> bool {
        cx.nets.level(self.wires.id) == Level::Low
    }

    /// Check what the device needs to answer the host.
    fn answer_check(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.wires.phy.answer_check(cx)?;
        let hclk = cx.shared::<Shared>().clocks.hclk();
        if hclk < LEAST_HCLK {
            return undefined("the OTG_FS with HCLK below 14.2 MHz");
        }
        if !std::mem::replace(&mut self.bus.is_turnaround_checked, true) {
            let turnaround = (self.gusbcfg & TRDT) >> TRDT.trailing_zeros();
            if turnaround < turnaround_least(hclk) {
                let by = "TRDT of OTG_GUSBCFG below the least for HCLK (RM0456 rev 7 table 758)";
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

    /// The host has let go of the reset at `now`.
    fn reset_end(&mut self, now: Time) {
        self.gintsts |= ENUMDNE;
        (self.bus.is_resetting, self.bus.heard) = (false, now);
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
        (self.is_attached && !self.bus.is_resetting).then_some(self.bus.heard + span)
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
        self.bus.frame = number;
        self.bus.sofs = self.bus.sofs.wrapping_add(1);
        // In shares of 5%, from 80%.
        let share = 16 + u64::from((self.dcfg & PFIVL) >> PFIVL.trailing_zeros());
        self.bus.period_end = Some(now + Time::from_us(50) * share);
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
            return undefined("a token to the OTG_FS with DAD of OTG_DCFG as before the reset");
        }
        if u32::from(address) != self.bus.address || n >= ENDPOINTS {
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
    fn store(&mut self, n: usize, toggle: bool, data: Vec<u8>) -> Result<(), PeripheralFault> {
        let endpoint = &mut self.outs[n];
        let count = data.len() as u32;
        let Some(room) = endpoint.room.checked_sub(count) else {
            return undefined("more data for an endpoint of the OTG_FS than its XFRSIZ");
        };
        endpoint.room = room;
        endpoint.packets -= 1;
        let is_last = endpoint.packets == 0 || count < endpoint.most(n);
        endpoint.naks |= is_last;
        let frame = self.bus.frame;
        self.receive.push(Entry { toggle, frame, data, ..Entry::of(Status::Data, n) });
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
        if endpoint.packets == 0 {
            endpoint.finish(XFRC);
        }
    }

    /// Report erratum 2.25.3 of ES0499 rev 12, for a packet to send from IN
    /// endpoint `n` that `is_empty`.
    fn empty_check(&self, n: usize, is_empty: bool, cx: &mut BusCx) {
        const WITHIN: u64 = 2;
        if is_empty && cx.cycle <= self.ins[n].enabled_at + WITHIN {
            let by = "an empty packet of the OTG_FS enabled within two cycles of the end of the \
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
        let endpoint = &mut self.outs[entry.endpoint];
        match entry.status {
            Status::GlobalNak => self.is_out_nak_read = self.naks_out,
            Status::DataDone => endpoint.finish(XFRC),
            Status::SetupDone => {
                endpoint.flags |= STUP;
                endpoint.is_enabled &= !endpoint.is_stale;
            }
            Status::Data if entry.data.is_empty() => Regs::packet_read(endpoint, &entry),
            Status::Data | Status::Setup => {}
        }
        Ok(entry.word())
    }

    /// The application has read a packet of data of `endpoint`.
    fn packet_read(endpoint: &mut Endpoint, entry: &Entry) {
        endpoint.bytes = endpoint.bytes.saturating_sub(entry.data.len() as u32);
        if endpoint.is_isochronous() {
            endpoint.count = if entry.toggle { 0b10 } else { 0 };
        }
    }

    /// Read a word of the receive FIFO.
    fn data_read(&mut self) -> Result<u32, PeripheralFault> {
        let (word, entry) = self.receive.read()?;
        if let Some(entry) = entry.filter(|entry| entry.status == Status::Data) {
            Regs::packet_read(&mut self.outs[entry.endpoint], &entry);
        }
        Ok(word)
    }

    /// Write a word to the transmit FIFO of IN endpoint `n`.
    fn data_write(&mut self, n: usize, word: u32) -> Result<(), PeripheralFault> {
        let Some(endpoint) = self.ins.get_mut(n).filter(|endpoint| endpoint.is_enabled) else {
            return undefined("a write to the FIFO of an endpoint of the OTG_FS without EPENA");
        };
        if endpoint.bytes == 0 {
            return undefined("more data to an endpoint of the OTG_FS than its XFRSIZ");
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
            let is_empty = self.receive.is_empty() && self.transmit.iter().all(Transmit::is_empty);
            if !is_empty {
                return unmodelled(
                    "the OTG_FS with data in its FIFOs, whose RAM PRAMPDS had switched off in Stop",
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
            return unmodelled("the OTG_FS with its clock disabled in RCC_AHB2ENR1");
        }
        if size != Size::Word {
            return unmodelled("an access to the OTG_FS that is not of a word");
        }
        self.memory_follow(cx)?;
        // Without its clock it is at fault only once it is attached.
        let _ = self.clock_follow(cx);
        self.pending_follow(cx);
        let offset = addr - self.base;
        self.interleaving_check(offset, cx);
        Ok(offset)
    }

    /// Report erratum 2.25.2 of ES0499 rev 12, by which the data is corrupted
    /// "if the application accesses a CSR register of a different endpoint
    /// between the CSR accesses for the last two 32-bit pushes".
    fn interleaving_check(&mut self, offset: u32, cx: &mut BusCx) {
        let Some(n) = self.lacks_word else { return };
        let is_endpoints = (reg::DIEPCTL0..0xD00).contains(&offset);
        if is_endpoints && registers::endpoint_register(offset).1 != n {
            self.lacks_word = None;
            let by = "a register of another endpoint of the OTG_FS accessed before the last word \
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
        if stops && self.is_attached {
            if shared.lpms > 1 {
                return unmodelled(
                    "Stop 2 or Stop 3 mode, in which the OTG_FS has no function, while it is \
                     attached",
                );
            }
            if self.pcgcctl & STPPCLK == 0 {
                return undefined(
                    "Stop mode with the OTG_FS attached and STPPCLK of OTG_PCGCCTL clear",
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
