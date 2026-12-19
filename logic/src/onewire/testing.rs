//! A controller for tests: a bench that stands in for a microcontroller on
//! the bus.

use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Resistances};
use microsim_core::sim::{Builder, TaskCx, Time};

/// The controller's timing, within the limits of the DS18B20 data sheet.
///
/// 19-7487 rev 6, AC Electrical Characteristics: a reset of 500 µs, with
/// presence sampled 70 µs after it and 500 µs to the first slot, and slots
/// of 70 µs whose lows are 6 µs for a 1 or a read and 60 µs for a 0. A read
/// samples 12 µs into the slot.
#[derive(Clone, Copy, Debug)]
pub struct Slots {
    /// How long a reset holds DQ low.
    pub reset_low: Time,
    /// When, after a reset, the presence pulse is sampled.
    pub presence: Time,
    /// How long after a reset the first slot starts.
    pub reset_high: Time,
    /// How long a slot lasts.
    pub slot: Time,
    /// How long a slot holds DQ low for a 1, or to read.
    pub low_1: Time,
    /// How long a slot holds DQ low for a 0.
    pub low_0: Time,
    /// When, into a read slot, DQ is sampled.
    pub sample: Time,
}

/// The timing the controller has unless a test says otherwise.
pub const SLOTS: Slots = Slots {
    reset_low: Time::from_us(500),
    presence: Time::from_us(70),
    reset_high: Time::from_us(500),
    slot: Time::from_us(70),
    low_1: Time::from_us(6),
    low_0: Time::from_us(60),
    sample: Time::from_us(12),
};

/// The controller of the bus, with an open-drain output on DQ and a
/// pull-up.
#[derive(Clone, Copy)]
pub struct Controller {
    /// The task the controller acts in.
    pub cx: TaskCx,
    /// Its driver on DQ.
    pub driver: DriverId,
    /// DQ, which it reads back.
    pub dq: NetId,
    /// Its timing.
    pub slots: Slots,
}

impl Controller {
    /// Put a pull-up on DQ, and a controller that leaves it high.
    pub fn on(sim: &mut Builder, dq: NetId) -> Controller {
        let pull_up = sim.add_driver(dq, Resistances::PLACEHOLDER);
        sim.drive(pull_up, Drive::PullUp);
        Controller {
            cx: sim.cx(),
            driver: sim.add_driver(dq, Resistances::PLACEHOLDER),
            dq,
            slots: SLOTS,
        }
    }

    /// Pull DQ low, or let it go high.
    pub fn low(self, low: bool) {
        self.cx.drive(self.driver, if low { Drive::Low } else { Drive::HighZ });
    }

    /// A reset.
    ///
    /// Returns the level of DQ where the presence pulse is sampled.
    pub async fn reset(self) -> Level {
        let s = self.slots;
        self.low(true);
        self.cx.delay(s.reset_low).await;
        self.low(false);
        self.cx.delay(s.presence).await;
        let presence = self.cx.level(self.dq);
        self.cx.delay(s.reset_high - s.presence).await;
        presence
    }

    /// A write slot.
    pub async fn write_bit(self, bit: bool) {
        let s = self.slots;
        let low = if bit { s.low_1 } else { s.low_0 };
        self.low(true);
        self.cx.delay(low).await;
        self.low(false);
        self.cx.delay(s.slot - low).await;
    }

    /// A read slot.
    ///
    /// Returns the level of DQ where it is sampled.
    pub async fn read_bit(self) -> Level {
        let s = self.slots;
        self.low(true);
        self.cx.delay(s.low_1).await;
        self.low(false);
        self.cx.delay(s.sample - s.low_1).await;
        let level = self.cx.level(self.dq);
        self.cx.delay(s.slot - s.sample).await;
        level
    }

    /// Write `byte`, the least significant bit first.
    pub async fn write(self, byte: u8) {
        for bit in 0..8 {
            self.write_bit(byte >> bit & 1 != 0).await;
        }
    }

    /// Read a byte, the least significant bit first. Panics where DQ is not a
    /// plain 0 or 1.
    pub async fn read(self) -> u8 {
        let mut byte = 0;
        for bit in 0..8 {
            let level = self.read_bit().await;
            byte |= u8::from(level.bit().expect("DQ is 0 or 1")) << bit;
        }
        byte
    }
}

/// The controller's side of a search, which returns the codes found in
/// order.
///
/// Application note 187, figure 2 and table 3: it takes the 0 path at a new
/// discrepancy, the 1 path at the last one, and the path of the last code
/// found before it.
pub async fn search(controller: Controller, command: u8) -> Vec<[u8; 8]> {
    let mut found = Vec::new();
    let mut last_discrepancy = 0;
    let mut code = [0u8; 8];
    loop {
        if controller.reset().await != Level::Low {
            return found;
        }
        controller.write(command).await;
        let mut discrepancy = 0;
        for index in 0..64 {
            let position = index + 1;
            let bit = controller.read_bit().await.bit();
            let complement = controller.read_bit().await.bit();
            let direction = match (bit, complement) {
                (Some(false), Some(false)) => {
                    let direction = match position.cmp(&last_discrepancy) {
                        std::cmp::Ordering::Equal => true,
                        std::cmp::Ordering::Greater => false,
                        std::cmp::Ordering::Less => code[index / 8] >> (index % 8) & 1 != 0,
                    };
                    if !direction {
                        discrepancy = position;
                    }
                    direction
                }
                (Some(bit), Some(complement)) if bit != complement => bit,
                _ => return found,
            };
            code[index / 8] &= !(1 << (index % 8));
            code[index / 8] |= u8::from(direction) << (index % 8);
            controller.write_bit(direction).await;
        }
        found.push(code);
        if discrepancy == 0 {
            return found;
        }
        last_discrepancy = discrepancy;
    }
}
