//! A general-purpose I/O port of the ATmega328P: PINx, DDRx and PORTx.
//!
//! Each pin holds a driver on a net. An output drives it strongly, an input
//! with its PORT bit set pulls it up, and a plain input leaves it alone.
//!
//! A peripheral can take a pin over, as the USART does with its TXD and RXD
//! pins, through a net of the chip's own that the port follows. See
//! [`Takeover`].
//!
//! The external and pin change interrupts watch the same nets, through the
//! same input synchroniser (see `exint`).
//!
//! Not modelled: the global pull-up disable bit (writing it is a fault in
//! the chip model).

use microsim_core::Finding;
use microsim_core::fault::Fault;
use microsim_core::peripheral::{BusCx as Cx, MemoryMapped, Peripheral, Size};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time};

/// How a peripheral takes over a pin of the port.
#[derive(Clone, Copy)]
pub enum Takeover {
    /// While the peripheral drives this net, the pin follows it. While it
    /// does not, the pin is the port's again.
    Output(NetId),
    /// While this net is high, the pin is an input whatever DDRx says: only
    /// the pull-up remains.
    Input(NetId),
}

pub struct Port {
    /// Data-space address of PINx. DDRx and PORTx follow.
    base: u16,
    /// Which bits have a pin behind them.
    mask: u8,
    ddr: u8,
    port: u8,
    /// Pins that peripherals can take over.
    takeovers: [Option<Takeover>; 8],
    nets: [NetId; 8],
    drivers: [DriverId; 8],
    /// What each pin's driver was last asked to do.
    driven: [Drive; 8],
    /// The nets of the takeovers are watched.
    watching: bool,
}

impl Port {
    /// Create a port whose pins are on `pin_nets`, with a driver on each.
    ///
    /// Bits outside `mask` have a net too, to keep indexing simple, but the
    /// port never drives or reads it.
    pub fn new(nets: &mut Nets, pin_nets: [NetId; 8], base: u16, mask: u8) -> Port {
        let drivers = pin_nets.map(|net| nets.add_driver(net));
        Port {
            base,
            mask,
            ddr: 0,
            port: 0,
            takeovers: [None; 8],
            nets: pin_nets,
            drivers,
            driven: [Drive::HighZ; 8],
            watching: false,
        }
    }

    /// Let a peripheral take over a pin.
    pub fn take_over(&mut self, bit: u8, takeover: Takeover) {
        self.takeovers[usize::from(bit)] = Some(takeover);
        self.watching = false;
    }

    /// The net a pin is connected to.
    pub fn net(&self, bit: u8) -> NetId {
        self.nets[usize::from(bit)]
    }

    /// Whether the chip has a pin for `bit`.
    pub fn has_pin(&self, bit: u8) -> bool {
        self.mask & (1 << bit) != 0
    }

    /// The address range of the registers.
    pub fn range(&self) -> (u16, u16) {
        (self.base, self.base + 2)
    }

    /// When the input synchroniser captured the pins for a read in `cycle`:
    /// half a clock period before the cycle starts. This is why a pin read
    /// by the instruction right after the one that changed it still shows
    /// the old level.
    pub(crate) fn sample_time(clock: &Clock, cycle: u64) -> Time {
        let end = clock.time_of_edge(cycle);
        let start = clock.time_of_edge(cycle.saturating_sub(1));
        Time::from_ps((start.as_ps() + end.as_ps()) / 2)
    }

    /// Read a register. The pins are as the input synchroniser captured
    /// them for a read in `cx.cycle`.
    ///
    /// A floating pin reads as 0, but on hardware it would be noise: if
    /// something on the board is connected to it, that is a finding. A pin
    /// nothing is connected to is usually one the firmware does not look
    /// at, although it reads the whole register. A pin driven to a level
    /// nobody knows reads as 0 and is always a finding.
    pub fn read(&self, addr: u16, cx: &mut Cx) -> u8 {
        match addr - self.base {
            0 => {
                let sample = Self::sample_time(cx.clock, cx.cycle);
                let mut value = 0;
                for bit in (0..8).filter(|&bit| self.mask & (1 << bit) != 0) {
                    let net = self.nets[bit];
                    match cx.nets.level_at(net, sample) {
                        Level::High => value |= 1 << bit,
                        Level::Floating if cx.nets.driver_count(net) > 1 => {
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

    /// Write a register. The pins follow in the poll after the write.
    pub fn write(&mut self, addr: u16, value: u8) {
        let value = value & self.mask;
        match addr - self.base {
            // Writing 1 to a PINx bit toggles the PORTx bit.
            0 => self.port ^= value,
            1 => self.ddr = value,
            _ => self.port = value,
        }
    }

    /// SBI or CBI on a register.
    pub fn write_bit(&mut self, addr: u16, bit: u8, value: bool) {
        let mask = 1 << bit;
        let register = if addr - self.base == 1 { self.ddr } else { self.port };
        match (addr - self.base, value) {
            (0, true) => self.write(addr, mask),
            (0, false) => {} // clearing a PINx bit does nothing
            (_, true) => self.write(addr, register | mask),
            (_, false) => self.write(addr, register & !mask),
        }
    }

    /// Ask for every pin whose drive has changed to be driven anew.
    fn drive_pins(&mut self, cx: &mut Cx) {
        for bit in 0..8 {
            if self.mask & (1 << bit) == 0 {
                continue;
            }
            let mut output = self.ddr & (1 << bit) != 0;
            let mut taken = None;
            match self.takeovers[bit] {
                Some(Takeover::Output(net)) => taken = Some(cx.nets.level(net)),
                Some(Takeover::Input(net)) => output &= cx.nets.level(net) != Level::High,
                None => {}
            }
            let high = self.port & (1 << bit) != 0;
            let drive = match (taken, output, high) {
                (Some(Level::High), ..) => Drive::High,
                (Some(Level::Low), ..) => Drive::Low,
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
    }
}

impl MemoryMapped for Port {
    fn read(&mut self, addr: u32, size: Size, cx: &mut Cx) -> Result<u32, Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(Port::read(self, addr as u16, cx)))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, _: &mut Cx) -> Result<(), Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Port::write(self, addr as u16, value as u8);
        Ok(())
    }

    fn write_bit(&mut self, addr: u32, bit: u8, value: bool, _: &mut Cx) -> Result<(), Fault> {
        Port::write_bit(self, addr as u16, bit, value);
        Ok(())
    }
}

/// A port drives its pins when it is polled: after a write to its
/// registers, and when a peripheral takes a pin over or lets go of it. A
/// write itself only changes the registers.
impl Peripheral for Port {
    fn poll(&mut self, cx: &mut Cx) {
        if !std::mem::replace(&mut self.watching, true) {
            for takeover in self.takeovers.into_iter().flatten() {
                let (Takeover::Output(net) | Takeover::Input(net)) = takeover;
                cx.watch(net);
            }
        }
        self.drive_pins(cx);
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::Effect;

    use super::*;

    /// The nets a port asks to watch when it is polled.
    fn asked(port: &mut Port, nets: &Nets) -> Vec<NetId> {
        let clock = Clock::new(16_000_000);
        let mut effects = Vec::new();
        let mut cx = Cx::new(0, nets, &clock, &mut effects);
        port.poll(&mut cx);
        cx.take_requests().1
    }

    /// A watch lasts, so the port asks once for each takeover, and again
    /// only when a peripheral takes another pin over.
    #[test]
    fn a_port_asks_to_watch_the_nets_of_its_takeovers_once() {
        let mut nets = Nets::new();
        let pins = std::array::from_fn(|bit| nets.add(format!("PD{bit}")));
        let (txd, rxen) = (nets.add("TXD"), nets.add("RXEN"));
        let mut port = Port::new(&mut nets, pins, 0x29, 0xFF);
        port.take_over(1, Takeover::Output(txd));
        assert_eq!(asked(&mut port, &nets), [txd]);
        assert_eq!(asked(&mut port, &nets), []);

        port.take_over(0, Takeover::Input(rxen));
        assert_eq!(asked(&mut port, &nets), [rxen, txd]);
        assert_eq!(asked(&mut port, &nets), []);
    }

    /// The chip polls a port after every access to its registers, so a
    /// write leaves the pins to that poll, which drives each changed pin
    /// once.
    #[test]
    fn a_write_changes_the_pins_in_the_poll_that_follows_it() {
        let mut nets = Nets::new();
        let pins = std::array::from_fn(|bit| nets.add(format!("PB{bit}")));
        let mut port = Port::new(&mut nets, pins, 0x23, 0xFF);
        let clock = Clock::new(16_000_000);
        let mut effects = Vec::new();
        let mut cx = Cx::new(7, &nets, &clock, &mut effects);
        port.write(0x24, 1 << 5); // DDRB: PB5 an output, low
        port.write_bit(0x25, 5, true); // PORTB: and high
        port.poll(&mut cx);
        let (driver, time) = (port.drivers[5], clock.time_of_edge(7));
        assert_eq!(effects, [Effect::Drive { driver, drive: Drive::High, time }]);
    }
}
