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

use crate::sim::net::{Drive, DriverId, Level, NetId, Nets};
use crate::sim::task::Cx;
use crate::sim::Time;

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
}

impl Port {
    /// Create a port and one net per pin, named like `PB5`.
    ///
    /// Bits outside `mask` get a net too, to keep indexing simple, but the
    /// port never drives or reads it.
    pub fn new(nets: &mut Nets, letter: char, base: u16, mask: u8) -> Port {
        let pin_nets: [NetId; 8] = std::array::from_fn(|bit| nets.add(format!("P{letter}{bit}")));
        let drivers = pin_nets.map(|net| nets.add_driver(net));
        Port { base, mask, ddr: 0, port: 0, peripheral_outputs: 0, peripheral_inputs: 0, nets: pin_nets, drivers, driven: [Drive::HighZ; 8] }
    }

    pub fn owns(&self, addr: u16) -> bool {
        (self.base..self.base + 3).contains(&addr)
    }

    /// The net a pin is connected to.
    pub fn net(&self, bit: u8) -> NetId {
        self.nets[usize::from(bit)]
    }

    /// Read a register. `sample` is the time at which the input
    /// synchroniser captured the pins for this read.
    pub fn read(&self, addr: u16, nets: &Nets, sample: Time) -> u8 {
        match addr - self.base {
            0 => {
                let mut value = 0;
                for bit in 0..8 {
                    // A floating or shorted pin reads as low. On hardware
                    // the value would be unpredictable.
                    if self.mask & (1 << bit) != 0 && nets.level_at(self.nets[bit], sample) == Level::High {
                        value |= 1 << bit;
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
