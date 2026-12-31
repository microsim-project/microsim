//! A general-purpose I/O port of the ATmega328P: PINx, DDRx and PORTx.
//!
//! Each pin holds a driver on a net. An output drives it strongly, an input
//! with its PORT bit set pulls it up, and a plain input leaves it alone. PINx
//! reads each pin by its voltage, with the input thresholds of the chip's
//! description.
//!
//! A peripheral can take a pin over, as the USART does with its TXD and RXD
//! pins, a timer with its compare outputs and the JTAG interface with its
//! four, through a net of the chip's own that the port follows. See
//! [`Takeover`]. Several can take one pin, as the SPI and Timer/Counter1 do
//! PB2 of the ATmega328P: their overrides combine as the datasheet's
//! override signals do (DS40002061B figure 14-5). The port can also tell a
//! peripheral a pin's direction, as the SPI needs SS's: see
//! [`Pins::direction`].
//!
//! The registers are [`Regs`]. An `async` function drives the pins from
//! them: it runs after a write, and when a takeover's net changes.
//!
//! The external and pin change interrupts watch the same nets, through the
//! same input synchroniser (see `exint`).
//!
//! On a chip with PUEx, as the ATtiny441 and 841, that enables the pull-ups in
//! place of PORTx (doc8495H section 10.2.1).
//!
//! PUD in MCUCR disables the pull-ups of all ports, through another net of the
//! chip's own: see [`Pins::pull_ups_disable_by`]. On a chip with PORTCR, that
//! disables them port by port as well, and has a port break before it makes:
//! see [`Pins::break_before_make_by`] and `portcr.rs`.
//!
//! A clock source can take XTAL1 and XTAL2 from their port, and give them back,
//! on a chip that changes its clock while it runs: see [`Pins::clocked_by`].

use std::iter;

use microsim_core::Finding;
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{
    Drive, DriverId, Electrical, Electricals, InputId, Level, NetId, Nets, Thresholds,
};
use microsim_core::sim::{Builder, Clock, Time, first};

use crate::ulp_erratum;

/// How a peripheral takes over a pin of the port.
#[derive(Clone, Copy)]
pub enum Takeover {
    /// While the peripheral drives this net, the pin is an output that follows
    /// it. While it does not, the pin is the port's again.
    Output(NetId),
    /// While this net is high, the pin is an input whatever DDRx says: only
    /// the pull-up remains.
    Input(NetId),
    /// While the peripheral drives this net, an output pin drives its level
    /// in place of PORTx's bit. DDRx still decides whether the pin is an
    /// output, and PORTx still whether an input has its pull-up. This is
    /// the port value override, PVOE and PVOV, of DS40002061B table 14-2.
    ///
    /// Of several of these and of [`Takeover::Output`] that are driven, the
    /// one added last has the pin.
    PortValue(NetId),
    /// While `enabled` is high, the pin is detached from the port: the port
    /// does not drive it, and the pin has a pull-up if `pull_up`, whatever
    /// PORTx and PUD say. Its bit of PINx reads 0 unless the port still
    /// `reads` it. This is the JTAG interface's (Atmel-7766J table 10-14), and
    /// the timer oscillator's of TOSC1 and TOSC2 (DS40002211A tables 13-22 and
    /// 13-23).
    Detached { enabled: NetId, pull_up: bool, reads: bool },
    /// While `enabled` is high, the pin is the peripheral's whatever DDRx
    /// says: it follows `value` while the peripheral drives that, and is an
    /// input otherwise, with its pull-up if PORTx says so. This is the
    /// override of AD7:0 by the external memory interface, DDOE, PVOE and
    /// PUOE all set, in DS40002211A table 13-4.
    Bus { enabled: NetId, value: NetId },
    /// While `enabled` is high, an output pin only pulls low, while PORTx's bit
    /// is clear or `value` is low, and the pin has no pull-up. DDRx still
    /// decides whether it is an output. This is the two-wire mode of the USI,
    /// in DS40002269A table 14-1.
    ///
    /// It comes before a [`Takeover::PortValue`] that was added before it. One
    /// that was added after it and is driven has the value of the pin, and this
    /// only when it is an output: PVOV is the other peripheral's and DDOV the
    /// USI's in DS40002167A table 9-4 and doc8303H table 10-12.
    OpenDrain { enabled: NetId, value: NetId },
}

impl Takeover {
    /// The nets the takeover follows.
    fn nets(self) -> impl Iterator<Item = NetId> {
        let (first, second) = match self {
            Takeover::Output(net)
            | Takeover::Input(net)
            | Takeover::PortValue(net)
            | Takeover::Detached { enabled: net, .. } => (net, None),
            Takeover::Bus { enabled, value } | Takeover::OpenDrain { enabled, value } => {
                (enabled, Some(value))
            }
        };
        iter::once(first).chain(second)
    }
}

/// A port's registers.
#[derive(Clone)]
pub struct Regs {
    /// Data-space address of PINx. DDRx and PORTx follow.
    base: u16,
    /// Which bits have a pin behind them.
    mask: u8,
    ddr: u8,
    port: u8,
    /// PUEx and its address, on a chip that has it.
    pue: Option<(u16, u8)>,
    nets: [NetId; 8],
    /// Each pin's input, which reads its net against the chip's rails.
    inputs: [Option<InputId>; 8],
    /// For each pin that can be detached from the port without the port
    /// reading it, the net that is high while it is.
    unread: [Option<NetId>; 8],
    /// See [`Pins::clocked_by`].
    clocked: [Option<NetId>; 8],
    /// The net that is high while the port breaks before it makes.
    break_before_make: Option<NetId>,
    /// The bits that the last write to DDRx made outputs with that net high,
    /// and the cycle from which they drive.
    opening: (u8, u64),
}

/// A port's side of its pins.
#[derive(Clone)]
pub struct Pins {
    /// Which bits have a pin behind them.
    mask: u8,
    nets: [NetId; 8],
    inputs: [Option<InputId>; 8],
    drivers: [DriverId; 8],
    /// What each pin's driver was last asked to do.
    driven: [Drive; 8],
    /// What peripherals take each pin over with.
    takeovers: [Vec<Takeover>; 8],
    /// For each pin whose direction a peripheral needs, a net of the chip's own
    /// and the driver on it, which the port drives high while DDRx makes the
    /// pin an output, and low while it does not.
    directions: [Option<(NetId, DriverId)>; 8],
    /// What each of those drivers was last asked to do.
    directions_driven: [Option<bool>; 8],
    /// The nets that each disable the pull-ups while they are high.
    pull_ups_disabled: Vec<NetId>,
    /// See [`Pins::clocked_by`].
    clocked: [Option<NetId>; 8],
    /// The net that is high while the port breaks before it makes.
    break_before_make: Option<NetId>,
}

pub type Port = Async<Regs>;

/// A port with its registers at `base`, and PUEx at `pue` where the chip has
/// it, driving `pins`.
pub fn port(pins: Pins, base: u16, pue: Option<u16>) -> Port {
    let unread = pins.takeovers.each_ref().map(|takeovers| {
        takeovers.iter().find_map(|&takeover| match takeover {
            Takeover::Detached { enabled, reads: false, .. } => Some(enabled),
            _ => None,
        })
    });
    let regs = Regs {
        base,
        mask: pins.mask,
        ddr: 0,
        port: 0,
        pue: pue.map(|address| (address, 0)),
        nets: pins.nets,
        inputs: pins.inputs,
        unread,
        clocked: pins.clocked,
        break_before_make: pins.break_before_make,
        opening: (0, 0),
    };
    Async::new(regs, move |cx| behaviour(cx, pins.clone()))
}

/// What a peripheral tells the port to toggle the bits `mask` of PORTx, as the
/// USI does with USITC (DS40002269A section 14.5.1).
pub(crate) fn toggle(mask: u8) -> Signal {
    Signal { number: 0, data: [mask.into(), 0] }
}

/// When the input synchroniser captured the pins for a read in `cycle`:
/// half a clock period before the cycle starts. This is why a pin read by
/// the instruction right after the one that changed it still shows the old
/// level.
pub(crate) fn sample_time(clock: &Clock, cycle: u64) -> Time {
    let end = clock.time_of_edge(cycle);
    let start = clock.cycle_start(cycle);
    Time::from_ps((start.as_ps() + end.as_ps()) / 2)
}

/// Drive the pins as the registers, the takeovers and PUD say, and again
/// whenever that can have changed: after a write, when a takeover's net or
/// PUD's changes, and when a pin that breaks before it makes is to drive.
async fn behaviour(cx: Cx<Regs>, mut pins: Pins) {
    // Always the same nets, so the waits for them are kept.
    let taken = pins.takeovers.iter().flatten().copied().flat_map(Takeover::nets);
    let mut waits = vec![cx.written()];
    let others = pins.pull_ups_disabled.iter().chain(pins.clocked.iter().flatten()).copied();
    waits.extend(taken.chain(others).map(|net| cx.changed(net)));
    let kept = waits.len();
    loop {
        let (ddr, port, (opening, until)) = cx.regs(|regs| (regs.ddr, regs.port, regs.opening));
        let pull_ups = cx.regs(|regs| regs.pue.map_or(regs.port, |(_, pue)| pue));
        let opens = opening != 0 && cx.now() < until;
        pins.drive(ddr, port, pull_ups, if opens { opening } else { 0 }, &cx);
        waits.truncate(kept);
        waits.iter_mut().for_each(Wait::renew);
        waits.extend(opens.then(|| cx.until(until)));
        first(&mut waits).await;
    }
}

impl Pins {
    /// The pins of a port on `nets`, with a driver on each, and an input
    /// with `thresholds` that reads it against the chip's rails. The driver of
    /// each is as `electricals` have it. The inputs of the bits in `gated` can
    /// be disabled, as DIDRn does (see [`crate::didr`]).
    ///
    /// Bits outside `mask` have a net too, to keep indexing simple, but the
    /// port never drives or reads it.
    ///
    /// # Panics
    ///
    /// If the chip has no rails, which a chip is not built without.
    pub fn new(
        sim: &mut Builder,
        nets: [NetId; 8],
        mask: u8,
        gated: u8,
        thresholds: &[(f64, Thresholds)],
        electricals: [impl Into<Electricals>; 8],
    ) -> Pins {
        let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
        let mut electricals = electricals.into_iter();
        let drivers =
            nets.map(|net| sim.driver_add(net, electricals.next().expect("one for each net")));
        let now = sim.now();
        let inputs = std::array::from_fn(|bit| {
            let net = nets[bit];
            let add = if gated & 1 << bit != 0 { Nets::input_add_gated } else { Nets::input_add };
            (mask & 1 << bit != 0)
                .then(|| add(sim.nets_mut(), net, rails, thresholds.to_vec(), now))
        });
        Pins {
            mask,
            nets,
            inputs,
            drivers,
            driven: [Drive::HighZ; 8],
            takeovers: Default::default(),
            directions: [None; 8],
            directions_driven: [None; 8],
            pull_ups_disabled: Vec::new(),
            clocked: [None; 8],
            break_before_make: None,
        }
    }

    /// Have no pull-ups while `net` is high, but for those that the JTAG
    /// interface has on its pins. This is PUD, DS40002061B section 14.4.1. With
    /// several such nets, any of them does it.
    pub fn pull_ups_disable_by(&mut self, net: NetId) {
        self.pull_ups_disabled.push(net);
    }

    /// Have a pin that a write to DDRx makes an output be tri-stated for a
    /// cycle first, while `net` is high. This is BBMx, doc8008H section 10.2.3:
    /// "an immediate tri-state period lasting one system clock cycle is
    /// introduced". There is none from output to input.
    ///
    /// The model has it only for a pin that DDRx makes an output, and not for
    /// one that a peripheral takes over, of which the datasheet says nothing.
    pub fn break_before_make_by(&mut self, net: NetId) {
        self.break_before_make = Some(net);
    }

    /// Have the pin be a clock source's while `net` is high, whatever else
    /// takes it over: the port neither drives nor pulls it, and its bits of the
    /// port's registers read 0. DS40002167A section 9.3.4: "If PB4 is used as a
    /// clock pin, DDB4, PORTB4 and PINB4 will all read 0."
    ///
    /// The registers keep what is written to them, and the port has the pin as
    /// they say once it is back. The datasheets do not say so.
    // TODO: measure on hardware what the registers have after that.
    pub fn clocked_by(&mut self, bit: u8, net: NetId) {
        self.clocked[usize::from(bit)] = Some(net);
    }

    /// Let a peripheral take over a pin, besides any that already do.
    pub fn take_over(&mut self, bit: u8, takeover: Takeover) {
        self.takeovers[usize::from(bit)].push(takeover);
    }

    /// The net that is high while DDRx makes the pin of `bit` an output, and
    /// low while it does not, whatever a takeover makes of the pin.
    pub fn direction(&mut self, bit: u8, sim: &mut Builder) -> NetId {
        let (net, _) = *self.directions[usize::from(bit)].get_or_insert_with(|| {
            let pin = sim.nets_mut().name(self.nets[usize::from(bit)]).to_owned();
            let net = sim.net_add(format!("{pin}_OUTPUT"));
            (net, sim.driver_add(net, Electrical::PLACEHOLDER))
        });
        net
    }

    /// The net a pin is connected to.
    pub fn net(&self, bit: u8) -> NetId {
        self.nets[usize::from(bit)]
    }

    /// The input that reads a pin against the chip's rails, which the
    /// peripherals that read the pin share with PINx.
    ///
    /// # Panics
    ///
    /// If the chip has no pin for `bit`.
    pub fn input(&self, bit: u8) -> InputId {
        self.inputs[usize::from(bit)].expect("a peripheral reads a pin the chip has")
    }

    /// Whether the chip has a pin for `bit`.
    pub fn has_pin(&self, bit: u8) -> bool {
        self.mask & (1 << bit) != 0
    }

    /// Ask for every pin whose drive has changed to be driven anew, at the
    /// cycle being processed, and every direction that a peripheral needs. The
    /// inputs in `pull_ups` have their pull-ups, and the outputs in `opening`
    /// do not drive yet.
    ///
    /// The takeovers that decide a pin's direction come first, then those
    /// that decide what an output drives: a pin forced to be an input
    /// drives no port value, as DDOE and PVOE combine in DS40002061B figure
    /// 14-5. A port value that is at a level nobody knows drives that.
    fn drive(&mut self, ddr: u8, port: u8, pull_ups: u8, opening: u8, cx: &Cx<Regs>) {
        cx.nets(|nets, _| {
            let disabled = self.pull_ups_disabled.iter().any(|&net| nets.level(net) == Level::High);
            for bit in (0..8).filter(|&bit| self.mask & (1 << bit) != 0) {
                let mut output = ddr & (1 << bit) != 0;
                let mut high = port & (1 << bit) != 0;
                let mut taken = None;
                let mut drain = None;
                let mut unknown = false;
                let mut forced = false;
                let mut pull_up = pull_ups & (1 << bit) != 0 && !disabled;
                for &takeover in &self.takeovers[bit] {
                    match takeover {
                        Takeover::Input(net) => output &= nets.level(net) != Level::High,
                        Takeover::Detached { enabled, pull_up: detached, .. }
                            if nets.level(enabled) == Level::High =>
                        {
                            (output, pull_up) = (false, detached);
                        }
                        Takeover::Bus { enabled, value } if nets.level(enabled) == Level::High => {
                            match nets.level(value) {
                                level @ (Level::High | Level::Low) => taken = Some(level),
                                _ => output = false,
                            }
                        }
                        Takeover::OpenDrain { enabled, value }
                            if nets.level(enabled) == Level::High =>
                        {
                            drain = Some(!high || nets.level(value) == Level::Low);
                            pull_up = false;
                        }
                        _ => {}
                    }
                }
                for &takeover in &self.takeovers[bit] {
                    if let Takeover::OpenDrain { .. } = takeover
                        && drain.is_some()
                    {
                        (high, unknown) = (false, false);
                    }
                    let net = match takeover {
                        Takeover::Output(net) => {
                            forced |= !matches!(nets.level(net), Level::Floating);
                            net
                        }
                        Takeover::PortValue(net) if output || forced => net,
                        _ => continue,
                    };
                    match nets.level(net) {
                        level @ (Level::High | Level::Low) => {
                            (high, unknown) = (level == Level::High, false);
                        }
                        Level::Unknown => unknown = true,
                        Level::Floating | Level::Conflict => {}
                    }
                }
                if let Some(low) = drain {
                    output &= low;
                }
                let opens = opening & (1 << bit) != 0 && !forced;
                output |= forced;
                let is_clocked =
                    self.clocked[bit].is_some_and(|net| nets.level(net) == Level::High);
                let drive = match (taken, output, if output { high } else { pull_up }) {
                    _ if is_clocked => Drive::HighZ,
                    (Some(Level::High), ..) => Drive::High,
                    (Some(Level::Low), ..) => Drive::Low,
                    (_, true, _) if opens => Drive::HighZ,
                    (_, true, _) if unknown => Drive::Unknown,
                    (_, true, true) => Drive::High,
                    (_, true, false) => Drive::Low,
                    (_, false, true) => Drive::PullUp,
                    (_, false, false) => Drive::HighZ,
                };
                if drive != self.driven[bit] {
                    self.driven[bit] = drive;
                    cx.drive(self.drivers[bit], drive);
                }
            }
        });
        self.directions_drive(ddr, cx);
    }

    /// Tell the peripherals which follow it whether each pin is an output by
    /// `ddr`.
    fn directions_drive(&mut self, ddr: u8, cx: &Cx<Regs>) {
        for bit in 0..8 {
            let Some((_, driver)) = self.directions[bit] else { continue };
            let output = ddr & (1 << bit) != 0;
            if self.directions_driven[bit] != Some(output) {
                self.directions_driven[bit] = Some(output);
                cx.drive(driver, if output { Drive::High } else { Drive::Low });
            }
        }
    }
}

impl Regs {
    /// Read a register. The pins are as the input synchroniser captured
    /// them for a read in `cx.cycle`.
    ///
    /// A pin reads by its voltage against the chip's rails, with the
    /// thresholds its description gives: see
    /// [`Nets::read`](microsim_core::sim::net::Nets::read). A pin driven
    /// between VIL and VIH, as by a part on a lower supply, reads as a
    /// level nobody knows. One driven from rails that nothing connects to
    /// the chip's floats.
    ///
    /// A floating pin reads as 0, but on hardware it would be noise: if
    /// something on the board is connected to it, that is a finding. A pin
    /// nothing is connected to is usually one the firmware does not look
    /// at, although it reads the whole register. A pin driven to a level
    /// nobody knows reads as 0 and is always a finding.
    fn get(&self, addr: u16, cx: &mut BusCx) -> u8 {
        if let Some((_, pue)) = self.pue.filter(|&(address, _)| address == addr) {
            return pue & !self.clocked_bits(cx.nets);
        }
        match addr - self.base {
            0 => {
                let sample = sample_time(cx.clock, cx.cycle);
                let mut value = 0;
                for bit in (0..8).filter(|&bit| self.mask & (1 << bit) != 0) {
                    let mut unread = self.unread[bit].into_iter().chain(self.clocked[bit]);
                    if unread.any(|enabled| cx.nets.level_at(enabled, sample) == Level::High) {
                        continue;
                    }
                    let net = self.nets[bit];
                    let input = self.inputs[bit].expect("a pin has an input");
                    if self.ddr & 1 << bit == 0 && cx.nets.is_shared(net) {
                        ulp_erratum::check(net, cx);
                    }
                    match cx.nets.reading_at(input, sample) {
                        Level::High => value |= 1 << bit,
                        Level::Floating if cx.nets.is_shared(net) => {
                            cx.report(Finding::floating_input(net, sample, "a PINx register"));
                        }
                        Level::Unknown | Level::Conflict => {
                            cx.report(Finding::unknown_input(net, sample, "a PINx register"));
                        }
                        _ => {}
                    }
                }
                value
            }
            1 => self.ddr & !self.clocked_bits(cx.nets),
            _ => self.port & !self.clocked_bits(cx.nets),
        }
    }

    /// The bits of the pins that are a clock source's.
    fn clocked_bits(&self, nets: &Nets) -> u8 {
        let is_clocked = |net: Option<NetId>| net.is_some_and(|net| nets.level(net) == Level::High);
        (0..8).filter(|&bit| is_clocked(self.clocked[bit])).fold(0, |bits, bit| bits | 1 << bit)
    }

    fn set(&mut self, addr: u16, value: u8, cx: &BusCx) {
        let value = value & self.mask;
        if let Some((_, pue)) = self.pue.as_mut().filter(|&&mut (address, _)| address == addr) {
            *pue = value;
            return;
        }
        match addr - self.base {
            // Writing 1 to a PINx bit toggles the PORTx bit.
            0 => self.port ^= value,
            1 => {
                let breaks =
                    self.break_before_make.is_some_and(|net| cx.nets.level(net) == Level::High);
                self.opening = (if breaks { value & !self.ddr } else { 0 }, cx.cycle + 1);
                self.ddr = value;
            }
            _ => self.port = value,
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(self.get(addr as u16, cx)))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.set(addr as u16, value as u8, cx);
        Ok(())
    }

    /// SBI or CBI on a register. On PINx only the one bit counts: setting
    /// it toggles the PORTx bit, and clearing it does nothing.
    fn bit_write(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (addr, mask) = (addr as u16, 1 << bit);
        let register = match self.pue {
            Some((address, pue)) if address == addr => pue,
            _ if addr == self.base + 1 => self.ddr,
            _ => self.port,
        };
        match (addr == self.base, value) {
            (true, true) => self.set(addr, mask, cx),
            (true, false) => {}
            (_, true) => self.set(addr, register | mask, cx),
            (_, false) => self.set(addr, register & !mask, cx),
        }
        Ok(())
    }
}

/// A write only changes the registers: the `async` function sees to the
/// pins.
impl Registers for Regs {
    /// See [`toggle`].
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.port ^= signal.data[0] as u8 & self.mask;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::{MemoryMapped, Peripheral, Waits};
    use microsim_core::sim::net::{Electrical, Threshold};
    use microsim_core::sim::{Effect, Sim};

    use super::*;

    /// Thresholds as parts of the supply.
    const CMOS: [(f64, Thresholds); 1] =
        Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.6) }.always();

    /// Port D on its nets, with TXD taking PD1 over.
    fn bench() -> (Sim, Port, [DriverId; 8], NetId) {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let u1 = sim.component_add("U1", None);
        sim.rails_set(u1, rails);
        let on = std::array::from_fn(|bit| sim.nets_mut().add(format!("PD{bit}")));
        let txd = sim.nets_mut().add("TXD");
        let mut pins =
            Pins::new(&mut sim.build(u1), on, 0xFF, 0, &CMOS, [Electrical::PLACEHOLDER; 8]);
        pins.take_over(1, Takeover::Output(txd));
        let drivers = pins.drivers;
        (sim, port(pins, 0x29, None), drivers, txd)
    }

    /// The port asks to watch the nets of its takeovers, and no other.
    #[test]
    fn a_port_watches_the_nets_of_its_takeovers() {
        let (sim, mut port, _, txd) = bench();
        let nets = sim.nets();
        let clock = Clock::new(16_000_000);
        let mut effects = Vec::new();
        let mut cx = BusCx::new(0, nets, &clock, &mut effects);
        let mut waits = Waits::default();
        waits.poll(&mut port, &mut cx);
        assert_eq!(waits.nets(), [txd]);
    }

    /// The chip polls a port after every access to its registers, so a
    /// write leaves the pins to that poll, which drives each changed pin
    /// once.
    #[test]
    fn a_write_changes_the_pins_in_the_poll_that_follows_it() {
        let (sim, mut port, drivers, _) = bench();
        let nets = sim.nets();
        let clock = Clock::new(16_000_000);
        let mut effects = Vec::new();
        let mut cx = BusCx::new(7, nets, &clock, &mut effects);
        port.write(0x2A, Size::Byte, 1 << 5, &mut cx).unwrap(); // DDRD: PD5 an output, low
        port.bit_write(0x2B, 5, true, &mut cx).unwrap(); // PORTD: and high
        port.poll(&mut cx);
        let (driver, time) = (drivers[5], clock.time_of_edge(7));
        assert_eq!(effects, [Effect::Drive { driver, drive: Drive::High, time }]);
    }

    /// DS40002061B section 14.2.2: "Writing a logic one to PINxn toggles
    /// the value of PORTxn, independent on the value of DDRxn. Note that
    /// the SBI instruction can be used to toggle one single bit in a
    /// port." So the bits of pins that read high stay as they are.
    #[test]
    fn setting_a_bit_of_pinx_toggles_that_bit_of_portx_and_no_other() {
        let (mut sim, mut port, drivers, _) = bench();
        let clock = Clock::new(16_000_000);
        sim.nets_mut().drive(drivers[2], Drive::High, Time::ZERO); // PD2 reads as 1
        let nets = sim.nets();
        let mut effects = Vec::new();
        let mut cx = BusCx::new(7, nets, &clock, &mut effects);
        port.write(0x2B, Size::Byte, 0b0100, &mut cx).unwrap();
        port.bit_write(0x29, 0, true, &mut cx).unwrap();
        assert_eq!(port.read(0x2B, Size::Byte, &mut cx), Ok(0b0101));
        port.bit_write(0x29, 0, false, &mut cx).unwrap();
        assert_eq!(port.read(0x2B, Size::Byte, &mut cx), Ok(0b0101), "clearing does nothing");
    }

    /// DS40002167A table 9-4: in the USI's two-wire mode DDOV has a pin drive
    /// only while the USI or PORTxn is low, and PVOV has the level of the SPI
    /// if that is on the pin too, and is low otherwise. A timer's output, which
    /// is added before the USI, does not come into it: table 9-8.
    #[test]
    fn a_port_value_added_after_an_open_drain_has_the_level_of_the_pin() {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let u1 = sim.component_add("U1", None);
        sim.rails_set(u1, rails);
        let bench = sim.component_add("bench", None);
        sim.rails_set(bench, rails);
        let on = std::array::from_fn(|bit| sim.nets_mut().add(format!("PA{bit}")));
        let nets = ["OC", "TWO_WIRE", "SDA", "MOSI"].map(|name| sim.nets_mut().add(name));
        let drivers = nets.map(|net| sim.build(bench).driver_add(net, Electrical::PLACEHOLDER));
        let [timer, enabled, value, spi] = nets;
        let mut pins =
            Pins::new(&mut sim.build(u1), on, 0xFF, 0, &CMOS, [Electrical::PLACEHOLDER; 8]);
        pins.take_over(4, Takeover::PortValue(timer));
        pins.take_over(4, Takeover::OpenDrain { enabled, value });
        pins.take_over(4, Takeover::PortValue(spi));
        let pa4 = pins.drivers[4];
        let mut port = port(pins, 0x20, None);
        let clock = Clock::new(16_000_000);
        let mut effects = Vec::new();
        let mut cx = BusCx::new(0, sim.nets(), &clock, &mut effects);
        port.write(0x21, Size::Byte, 1 << 4, &mut cx).unwrap();
        port.write(0x22, Size::Byte, 1 << 4, &mut cx).unwrap();
        for (levels, expected) in [
            // OC, TWO_WIRE, SDA and MOSI.
            ([Drive::High, Drive::High, Drive::Low, Drive::HighZ], Drive::Low),
            ([Drive::High, Drive::High, Drive::Low, Drive::High], Drive::High),
            ([Drive::High, Drive::High, Drive::High, Drive::Low], Drive::HighZ),
            ([Drive::Low, Drive::Low, Drive::Low, Drive::HighZ], Drive::Low),
        ] {
            for (driver, drive) in drivers.into_iter().zip(levels) {
                sim.nets_mut().drive(driver, drive, Time::ZERO);
            }
            let mut effects = Vec::new();
            port.poll(&mut BusCx::new(0, sim.nets(), &clock, &mut effects));
            let mut drives = effects.into_iter().filter_map(|effect| match effect {
                Effect::Drive { driver, drive, .. } if driver == pa4 => Some(drive),
                _ => None,
            });
            assert_eq!(drives.next_back(), Some(expected), "{levels:?}");
        }
    }

    /// DS40002061B table 14-2: with the port value overridden, an output
    /// drives PVOV in place of PORTxn, while DDxn still enables the output
    /// driver and an input keeps its pull-up as PORTxn says.
    #[test]
    fn a_port_value_override_sets_what_an_output_drives() {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let u1 = sim.component_add("U1", None);
        sim.rails_set(u1, rails);
        let bench = sim.component_add("bench", None);
        sim.rails_set(bench, rails);
        let on = std::array::from_fn(|bit| sim.nets_mut().add(format!("PD{bit}")));
        let value = sim.nets_mut().add("OC0A");
        let timer = sim.build(bench).driver_add(value, Electrical::PLACEHOLDER);
        let mut pins =
            Pins::new(&mut sim.build(u1), on, 0xFF, 0, &CMOS, [Electrical::PLACEHOLDER; 8]);
        pins.take_over(6, Takeover::PortValue(value));
        let pd6 = pins.drivers[6];
        let mut port = port(pins, 0x29, None);
        let clock = Clock::new(16_000_000);
        let mut drives = Vec::new();
        let mut step = |nets: &Nets, ddr: u8, portd: u8| {
            let mut effects = Vec::new();
            let mut cx = BusCx::new(0, nets, &clock, &mut effects);
            port.write(0x2A, Size::Byte, ddr.into(), &mut cx).unwrap();
            port.write(0x2B, Size::Byte, portd.into(), &mut cx).unwrap();
            port.poll(&mut cx);
            for effect in effects {
                if let Effect::Drive { driver, drive, .. } = effect
                    && driver == pd6
                {
                    drives.push(drive);
                }
            }
        };
        step(sim.nets(), 1 << 6, 1 << 6); // not overridden: PORTD6
        sim.nets_mut().drive(timer, Drive::Low, Time::ZERO);
        step(sim.nets(), 1 << 6, 1 << 6); // overridden low
        step(sim.nets(), 0, 1 << 6); // an input with its pull-up
        step(sim.nets(), 0, 0); // an input without
        assert_eq!(drives, [Drive::High, Drive::Low, Drive::PullUp, Drive::HighZ]);
    }

    /// DS40002211A table 13-4: while SRE takes AD0 over, the interface's
    /// value overrides PORTA0 and DDA0, and while the interface lets the
    /// line go, the pin is an input with its pull-up if PORTA0 is set. With
    /// SRE clear the pin is the port's.
    #[test]
    fn a_bus_takeover_drives_the_pin_or_lets_it_go_whatever_ddrx_says() {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let u1 = sim.component_add("U1", None);
        sim.rails_set(u1, rails);
        let bench = sim.component_add("bench", None);
        sim.rails_set(bench, rails);
        let on = std::array::from_fn(|bit| sim.nets_mut().add(format!("PA{bit}")));
        let (sre, ad0) = (sim.nets_mut().add("SRE"), sim.nets_mut().add("AD0"));
        let enable = sim.build(bench).driver_add(sre, Electrical::PLACEHOLDER);
        let value = sim.build(bench).driver_add(ad0, Electrical::PLACEHOLDER);
        let mut pins =
            Pins::new(&mut sim.build(u1), on, 0xFF, 0, &CMOS, [Electrical::PLACEHOLDER; 8]);
        pins.take_over(0, Takeover::Bus { enabled: sre, value: ad0 });
        let pa0 = pins.drivers[0];
        let mut port = port(pins, 0x20, None);
        let clock = Clock::new(16_000_000);
        let mut drives = Vec::new();
        let mut step = |nets: &Nets, ddr: u8, porta: u8| {
            let mut effects = Vec::new();
            let mut cx = BusCx::new(0, nets, &clock, &mut effects);
            port.write(0x21, Size::Byte, ddr.into(), &mut cx).unwrap();
            port.write(0x22, Size::Byte, porta.into(), &mut cx).unwrap();
            port.poll(&mut cx);
            for effect in effects {
                if let Effect::Drive { driver, drive, .. } = effect
                    && driver == pa0
                {
                    drives.push(drive);
                }
            }
        };
        sim.nets_mut().drive(value, Drive::Low, Time::ZERO);
        step(sim.nets(), 1, 1); // SRE clear: PORTA0
        sim.nets_mut().drive(enable, Drive::High, Time::ZERO);
        step(sim.nets(), 1, 1); // the interface drives low
        sim.nets_mut().drive(value, Drive::HighZ, Time::ZERO);
        step(sim.nets(), 1, 1); // and lets go: an input with its pull-up
        step(sim.nets(), 1, 0); // an input without
        sim.nets_mut().drive(enable, Drive::Low, Time::ZERO);
        step(sim.nets(), 1, 0); // SRE clear again: PORTA0
        assert_eq!(drives, [Drive::High, Drive::Low, Drive::PullUp, Drive::HighZ, Drive::Low]);
    }
}
