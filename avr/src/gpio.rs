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
//! [`Pins::report_direction`].
//!
//! The registers are [`Regs`]. An `async` function drives the pins from
//! them: it runs after a write, and when a takeover's net changes.
//!
//! The external and pin change interrupts watch the same nets, through the
//! same input synchroniser (see `exint`).
//!
//! PUD in MCUCR disables the pull-ups of all ports, through another net of the
//! chip's own: see [`Pins::disable_pull_ups_by`].
//!
//! A peripheral can also disable a pin's digital input, as DIDRx do: its bit
//! of PINx then reads 0. See [`Takeover::DigitalInputOff`].

use std::iter;

use microsim_core::Finding;
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electricals, InputId, Level, NetId, Thresholds};
use microsim_core::sim::{Builder, Clock, Time, first};

/// How a peripheral takes over a pin of the port.
#[derive(Clone, Copy)]
pub enum Takeover {
    /// While the peripheral drives this net, the pin follows it. While it
    /// does not, the pin is the port's again.
    Output(NetId),
    /// While this net is high, the pin is an input whatever DDRx says: only
    /// the pull-up remains.
    Input(NetId),
    /// While the peripheral drives this net, an output pin drives its level
    /// in place of PORTx's bit. DDRx still decides whether the pin is an
    /// output, and PORTx still whether an input has its pull-up. This is
    /// the port value override, PVOE and PVOV, of DS40002061B table 14-2.
    PortValue(NetId),
    /// While this net is high, the pin is the JTAG interface's: the port
    /// neither drives it nor reads it, and its bit of PINx reads 0. The pin
    /// has a pull-up if `pull_up`, whatever PORTx and PUD say. Atmel-7766J
    /// table 10-14.
    Jtag { enabled: NetId, pull_up: bool },
    /// While `enabled` is high, the pin is the peripheral's whatever DDRx
    /// says: it follows `value` while the peripheral drives that, and is an
    /// input otherwise, with its pull-up if PORTx says so. This is the
    /// override of AD7:0 by the external memory interface, DDOE, PVOE and
    /// PUOE all set, in DS40002211A table 13-4.
    Bus { enabled: NetId, value: NetId },
    /// While this net is high, the pin's digital input is disabled and its
    /// bit of PINx reads 0, as DIDR0 to DIDR2 have it (DS40002211A sections
    /// 25.2.3, 26.8.6 and 26.8.7). The pin is otherwise the port's, and the
    /// port needs not follow the net, as it only changes what PINx reads.
    DigitalInputOff(NetId),
}

impl Takeover {
    /// The nets the port follows for the takeover.
    fn nets(self) -> impl Iterator<Item = NetId> {
        let (first, second) = match self {
            Takeover::Output(net)
            | Takeover::Input(net)
            | Takeover::PortValue(net)
            | Takeover::Jtag { enabled: net, .. } => (Some(net), None),
            Takeover::Bus { enabled, value } => (Some(enabled), Some(value)),
            Takeover::DigitalInputOff(_) => (None, None),
        };
        first.into_iter().chain(second)
    }

    /// The net that is high while the takeover disables the pin's digital
    /// input, if it does.
    fn digital_input_off(self) -> Option<NetId> {
        match self {
            Takeover::Jtag { enabled: net, .. } | Takeover::DigitalInputOff(net) => Some(net),
            _ => None,
        }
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
    nets: [NetId; 8],
    /// Each pin's input, which reads its net against the chip's rails.
    inputs: [Option<InputId>; 8],
    /// For each pin, the nets that are high while a takeover disables its
    /// digital input, as the JTAG interface and DIDRx do.
    inputs_off: [Vec<NetId>; 8],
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
    /// For each pin whose direction a peripheral needs, a driver on a net
    /// of the chip's own that the port drives high while DDRx makes the pin
    /// an output, and low while it does not.
    directions: [Option<DriverId>; 8],
    /// What each of those drivers was last asked to do.
    directions_driven: [Option<bool>; 8],
    /// The net that is high while PUD disables the pull-ups.
    pull_ups_disabled: Option<NetId>,
}

pub type Port = Async<Regs>;

/// A port with its registers at `base`, driving `pins`.
pub fn port(pins: Pins, base: u16) -> Port {
    let inputs_off = pins.takeovers.each_ref().map(|takeovers| {
        takeovers.iter().filter_map(|&takeover| takeover.digital_input_off()).collect()
    });
    let (mask, nets, inputs) = (pins.mask, pins.nets, pins.inputs);
    let regs = Regs { base, mask, ddr: 0, port: 0, nets, inputs, inputs_off };
    Async::new(regs, move |cx| behaviour(cx, pins.clone()))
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
/// whenever that can have changed: after a write, and when a takeover's
/// net or PUD's changes.
async fn behaviour(cx: Cx<Regs>, mut pins: Pins) {
    loop {
        let (ddr, port) = cx.regs(|regs| (regs.ddr, regs.port));
        pins.drive(ddr, port, &cx);
        let taken = pins.takeovers.iter().flatten().copied().flat_map(Takeover::nets);
        let nets: Vec<NetId> = taken.chain(pins.pull_ups_disabled).collect();
        let changed = nets.into_iter().map(|net| cx.changed(net));
        first(iter::once(cx.written()).chain(changed)).await;
    }
}

impl Pins {
    /// The pins of a port on `nets`, with a driver on each, and an input
    /// with `thresholds` that reads it against the chip's rails. The driver of
    /// each is as `electricals` have it.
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
        thresholds: &[(f64, Thresholds)],
        electricals: [impl Into<Electricals>; 8],
    ) -> Pins {
        let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
        let mut electricals = electricals.into_iter();
        let drivers =
            nets.map(|net| sim.add_driver(net, electricals.next().expect("one for each net")));
        let now = sim.now();
        let inputs = std::array::from_fn(|bit| {
            let net = nets[bit];
            (mask & 1 << bit != 0)
                .then(|| sim.nets_mut().add_input(net, rails, thresholds.to_vec(), now))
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
            pull_ups_disabled: None,
        }
    }

    /// Have no pull-ups while `net` is high, but for those that the JTAG
    /// interface has on its pins. This is PUD, DS40002061B section 14.4.1.
    pub fn disable_pull_ups_by(&mut self, net: NetId) {
        self.pull_ups_disabled = Some(net);
    }

    /// Let a peripheral take over a pin, besides any that already do.
    pub fn take_over(&mut self, bit: u8, takeover: Takeover) {
        self.takeovers[usize::from(bit)].push(takeover);
    }

    /// Drive `driver` high while DDRx makes the pin of `bit` an output, and
    /// low while it does not, whatever a takeover makes of the pin.
    ///
    /// # Panics
    ///
    /// If another driver already reports the pin's direction.
    pub fn report_direction(&mut self, bit: u8, driver: DriverId) {
        let reported = self.directions[usize::from(bit)].replace(driver);
        assert!(reported.is_none(), "two drivers report the direction of bit {bit} of a port");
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
    /// cycle being processed, and every direction that a peripheral needs.
    ///
    /// The takeovers that decide a pin's direction come first, then those
    /// that decide what an output drives: a pin forced to be an input
    /// drives no port value, as DDOE and PVOE combine in DS40002061B figure
    /// 14-5. A port value that is at a level nobody knows drives that.
    fn drive(&mut self, ddr: u8, port: u8, cx: &Cx<Regs>) {
        cx.nets(|nets, _| {
            let disabled = self.pull_ups_disabled.is_some_and(|net| nets.level(net) == Level::High);
            for bit in (0..8).filter(|&bit| self.mask & (1 << bit) != 0) {
                let mut output = ddr & (1 << bit) != 0;
                let mut high = port & (1 << bit) != 0;
                let mut taken = None;
                let mut unknown = false;
                let mut pull_up = high && !disabled;
                for &takeover in &self.takeovers[bit] {
                    match takeover {
                        Takeover::Input(net) => output &= nets.level(net) != Level::High,
                        Takeover::Jtag { enabled, pull_up: jtag }
                            if nets.level(enabled) == Level::High =>
                        {
                            (output, pull_up) = (false, jtag);
                        }
                        Takeover::Bus { enabled, value } if nets.level(enabled) == Level::High => {
                            match nets.level(value) {
                                level @ (Level::High | Level::Low) => taken = Some(level),
                                _ => output = false,
                            }
                        }
                        _ => {}
                    }
                }
                for &takeover in &self.takeovers[bit] {
                    match takeover {
                        Takeover::Output(net) => taken = Some(nets.level(net)),
                        Takeover::PortValue(net) if output => match nets.level(net) {
                            Level::High => high = true,
                            Level::Low => high = false,
                            Level::Unknown => unknown = true,
                            Level::Floating | Level::Conflict => {}
                        },
                        _ => {}
                    }
                }
                let drive = match (taken, output, if output { high } else { pull_up }) {
                    (Some(Level::High), ..) => Drive::High,
                    (Some(Level::Low), ..) => Drive::Low,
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
        for bit in 0..8 {
            let Some(driver) = self.directions[bit] else { continue };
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
        match addr - self.base {
            0 => {
                let sample = sample_time(cx.clock, cx.cycle);
                let mut value = 0;
                for bit in (0..8).filter(|&bit| self.mask & (1 << bit) != 0) {
                    let off = |&net: &NetId| cx.nets.level_at(net, sample) == Level::High;
                    if self.inputs_off[bit].iter().any(off) {
                        continue;
                    }
                    let net = self.nets[bit];
                    let input = self.inputs[bit].expect("a pin has an input");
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
            1 => self.ddr,
            _ => self.port,
        }
    }

    fn set(&mut self, addr: u16, value: u8) {
        let value = value & self.mask;
        match addr - self.base {
            // Writing 1 to a PINx bit toggles the PORTx bit.
            0 => self.port ^= value,
            1 => self.ddr = value,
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
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.set(addr as u16, value as u8);
        Ok(())
    }

    /// SBI or CBI on a register. On PINx only the one bit counts: setting
    /// it toggles the PORTx bit, and clearing it does nothing.
    fn write_bit(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (addr, mask) = (addr as u16, 1 << bit);
        let register = if addr - self.base == 1 { self.ddr } else { self.port };
        match (addr - self.base, value) {
            (0, true) => self.set(addr, mask),
            (0, false) => {}
            (_, true) => self.set(addr, register | mask),
            (_, false) => self.set(addr, register & !mask),
        }
        Ok(())
    }
}

/// A write only changes the registers: the `async` function sees to the
/// pins.
impl Registers for Regs {}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::{MemoryMapped, Peripheral, Waits};
    use microsim_core::sim::net::{Electrical, Nets, Threshold};
    use microsim_core::sim::{Effect, Sim};

    use super::*;

    /// Thresholds as parts of the supply.
    const CMOS: [(f64, Thresholds); 1] =
        Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.6) }.always();

    /// Port D on its nets, with TXD taking PD1 over.
    fn bench() -> (Sim, Port, [DriverId; 8], NetId) {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let u1 = sim.add_component("U1", None);
        sim.set_rails(u1, rails);
        let on = std::array::from_fn(|bit| sim.nets_mut().add(format!("PD{bit}")));
        let txd = sim.nets_mut().add("TXD");
        let mut pins = Pins::new(&mut sim.build(u1), on, 0xFF, &CMOS, [Electrical::PLACEHOLDER; 8]);
        pins.take_over(1, Takeover::Output(txd));
        let drivers = pins.drivers;
        (sim, port(pins, 0x29), drivers, txd)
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
        port.write_bit(0x2B, 5, true, &mut cx).unwrap(); // PORTD: and high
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
        port.write_bit(0x29, 0, true, &mut cx).unwrap();
        assert_eq!(port.read(0x2B, Size::Byte, &mut cx), Ok(0b0101));
        port.write_bit(0x29, 0, false, &mut cx).unwrap();
        assert_eq!(port.read(0x2B, Size::Byte, &mut cx), Ok(0b0101), "clearing does nothing");
    }

    /// DS40002061B table 14-2: with the port value overridden, an output
    /// drives PVOV in place of PORTxn, while DDxn still enables the output
    /// driver and an input keeps its pull-up as PORTxn says.
    #[test]
    fn a_port_value_override_sets_what_an_output_drives() {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let u1 = sim.add_component("U1", None);
        sim.set_rails(u1, rails);
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, rails);
        let on = std::array::from_fn(|bit| sim.nets_mut().add(format!("PD{bit}")));
        let value = sim.nets_mut().add("OC0A");
        let timer = sim.build(bench).add_driver(value, Electrical::PLACEHOLDER);
        let mut pins = Pins::new(&mut sim.build(u1), on, 0xFF, &CMOS, [Electrical::PLACEHOLDER; 8]);
        pins.take_over(6, Takeover::PortValue(value));
        let pd6 = pins.drivers[6];
        let mut port = port(pins, 0x29);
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
        let rails = sim.add_rails("VCC", "GND");
        let u1 = sim.add_component("U1", None);
        sim.set_rails(u1, rails);
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, rails);
        let on = std::array::from_fn(|bit| sim.nets_mut().add(format!("PA{bit}")));
        let (sre, ad0) = (sim.nets_mut().add("SRE"), sim.nets_mut().add("AD0"));
        let enable = sim.build(bench).add_driver(sre, Electrical::PLACEHOLDER);
        let value = sim.build(bench).add_driver(ad0, Electrical::PLACEHOLDER);
        let mut pins = Pins::new(&mut sim.build(u1), on, 0xFF, &CMOS, [Electrical::PLACEHOLDER; 8]);
        pins.take_over(0, Takeover::Bus { enabled: sre, value: ad0 });
        let pa0 = pins.drivers[0];
        let mut port = port(pins, 0x20);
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

    /// DS40002211A section 26.8.6: "The corresponding PIN Register bit will
    /// always read as zero when this bit is set." The pin still drives as
    /// PORTxn says, and the port does not follow the net.
    #[test]
    fn a_pin_whose_digital_input_is_off_reads_0_in_pinx() {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let u1 = sim.add_component("U1", None);
        sim.set_rails(u1, rails);
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, rails);
        let on = std::array::from_fn(|bit| sim.nets_mut().add(format!("PF{bit}")));
        let adc0d = sim.nets_mut().add("ADC0D");
        let didr = sim.build(bench).add_driver(adc0d, Electrical::PLACEHOLDER);
        let mut pins = Pins::new(&mut sim.build(u1), on, 0xFF, &CMOS, [Electrical::PLACEHOLDER; 8]);
        pins.take_over(0, Takeover::DigitalInputOff(adc0d));
        let mut port = port(pins, 0x2F);
        let clock = Clock::new(16_000_000);
        let mut effects = Vec::new();
        let mut cx = BusCx::new(0, sim.nets(), &clock, &mut effects);
        port.write(0x30, Size::Byte, 0b11, &mut cx).unwrap(); // DDRF: PF1:0 outputs
        port.write(0x31, Size::Byte, 0b11, &mut cx).unwrap(); // PORTF: high
        let mut waits = Waits::default();
        waits.poll(&mut port, &mut cx);
        assert!(!waits.nets().contains(&adc0d), "the port does not follow ADC0D");
        for effect in effects {
            if let Effect::Drive { driver, drive, time } = effect {
                sim.nets_mut().drive(driver, drive, time);
            }
        }
        sim.nets_mut().drive(didr, Drive::High, Time::ZERO);
        let mut effects = Vec::new();
        let mut cx = BusCx::new(10, sim.nets(), &clock, &mut effects);
        assert_eq!(port.read(0x2F, Size::Byte, &mut cx), Ok(0b10));
    }
}
