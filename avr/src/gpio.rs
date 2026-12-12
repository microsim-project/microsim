//! A general-purpose I/O port of the ATmega328P: PINx, DDRx and PORTx.
//!
//! Each pin holds a driver on a net. An output drives it strongly, an input
//! with its PORT bit set pulls it up, and a plain input leaves it alone.
//!
//! A peripheral can take a pin over, as the USART does with its TXD and RXD
//! pins. The port then stops driving it.
//!
//! Not modelled: pin-change and external interrupts, and the global pull-up
//! disable bit (writing it is a fault in the chip model).

use microsim_core::Finding;
use microsim_core::fault::Fault;
use microsim_core::peripheral::{BusCx as Cx, MemoryMapped, Peripheral, Size};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time};

pub struct Port {
    /// Data-space address of PINx. DDRx and PORTx follow.
    base: u16,
    /// Which bits have a pin behind them.
    mask: u8,
    ddr: u8,
    port: u8,
    /// Pins a peripheral drives itself: the port lets go of them.
    peripheral_outputs: u8,
    /// Pins a peripheral forces to be inputs: only the pull-up remains.
    peripheral_inputs: u8,
    nets: [NetId; 8],
    drivers: [DriverId; 8],
    /// What each pin's driver was last asked to do.
    driven: [Drive; 8],
    /// How many drivers the chip itself has on each pin: more than that,
    /// and something on the board is connected.
    chip_drivers: [usize; 8],
}

impl Port {
    /// Create a port and one net per pin, named like `PB5`.
    ///
    /// Bits outside `mask` get a net too, to keep indexing simple, but the
    /// port never drives or reads it.
    pub fn new(nets: &mut Nets, letter: char, base: u16, mask: u8) -> Port {
        let pin_nets: [NetId; 8] = std::array::from_fn(|bit| nets.add(format!("P{letter}{bit}")));
        let drivers = pin_nets.map(|net| nets.add_driver(net));
        Port {
            base,
            mask,
            ddr: 0,
            port: 0,
            peripheral_outputs: 0,
            peripheral_inputs: 0,
            nets: pin_nets,
            drivers,
            driven: [Drive::HighZ; 8],
            chip_drivers: [1; 8],
        }
    }

    /// Note that a peripheral has a driver of its own on a pin, besides the
    /// port's, so that it does not count as something on the board.
    pub fn add_chip_driver(&mut self, bit: u8) {
        self.chip_drivers[usize::from(bit)] += 1;
    }

    /// The net a pin is connected to.
    pub fn net(&self, bit: u8) -> NetId {
        self.nets[usize::from(bit)]
    }

    /// The address range of the registers.
    pub fn range(&self) -> (u16, u16) {
        (self.base, self.base + 2)
    }

    /// When the input synchroniser captured the pins for a read in `cycle`:
    /// half a clock period before the cycle starts. This is why a pin read
    /// by the instruction right after the one that changed it still shows
    /// the old level.
    fn sample_time(clock: &Clock, cycle: u64) -> Time {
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
    /// at, although it reads the whole register.
    pub fn read(&self, addr: u16, cx: &mut Cx) -> u8 {
        match addr - self.base {
            0 => {
                let sample = Self::sample_time(cx.clock, cx.cycle);
                let mut value = 0;
                for bit in (0..8).filter(|&bit| self.mask & (1 << bit) != 0) {
                    let net = self.nets[bit];
                    match cx.nets.level_at(net, sample) {
                        Level::High => value |= 1 << bit,
                        Level::Floating if cx.nets.driver_count(net) > self.chip_drivers[bit] => {
                            cx.report(Finding::floating_input(net, sample, "a PINx register"));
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

    /// Write a register; the pins change at `cx.cycle`.
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut Cx) {
        let value = value & self.mask;
        match addr - self.base {
            // Writing 1 to a PINx bit toggles the PORTx bit.
            0 => self.port ^= value,
            1 => self.ddr = value,
            _ => self.port = value,
        }
        self.drive_pins(cx);
    }

    /// SBI or CBI on a register.
    pub fn write_bit(&mut self, addr: u16, bit: u8, value: bool, cx: &mut Cx) {
        let mask = 1 << bit;
        let register = if addr - self.base == 1 { self.ddr } else { self.port };
        match (addr - self.base, value) {
            (0, true) => self.write(addr, mask, cx),
            (0, false) => {} // clearing a PINx bit does nothing
            (_, true) => self.write(addr, register | mask, cx),
            (_, false) => self.write(addr, register & !mask, cx),
        }
    }

    /// Tell the port which pins peripherals have taken over, from `cx.cycle`.
    pub fn set_overrides(&mut self, outputs: u8, inputs: u8, cx: &mut Cx) {
        if (outputs, inputs) != (self.peripheral_outputs, self.peripheral_inputs) {
            self.peripheral_outputs = outputs;
            self.peripheral_inputs = inputs;
            self.drive_pins(cx);
        }
    }

    /// Ask for every pin whose drive has changed to be driven anew.
    fn drive_pins(&mut self, cx: &mut Cx) {
        for bit in 0..8 {
            if self.mask & (1 << bit) == 0 {
                continue;
            }
            let taken = self.peripheral_outputs & (1 << bit) != 0;
            let output = self.ddr & (1 << bit) != 0 && self.peripheral_inputs & (1 << bit) == 0;
            let high = self.port & (1 << bit) != 0;
            let drive = match (output, high) {
                _ if taken => Drive::HighZ,
                (true, true) => Drive::High,
                (true, false) => Drive::Low,
                (false, true) => Drive::PullUp,
                (false, false) => Drive::HighZ,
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

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut Cx) -> Result<(), Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Port::write(self, addr as u16, value as u8, cx);
        Ok(())
    }

    fn write_bit(&mut self, addr: u32, bit: u8, value: bool, cx: &mut Cx) -> Result<(), Fault> {
        Port::write_bit(self, addr as u16, bit, value, cx);
        Ok(())
    }
}

/// A port only changes when it is written, so there is nothing to poll.
impl Peripheral for Port {
    fn poll(&mut self, _: &mut Cx) {}
}
