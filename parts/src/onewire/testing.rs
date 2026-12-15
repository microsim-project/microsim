//! A controller for tests: a bench that stands in for a microcontroller on
//! the bus.

use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Sim, TaskCx, Time};

/// The controller's timing, within the limits of the DS18B20 data sheet.
///
/// 19-7487 rev 6, AC Electrical Characteristics: a reset of 500 µs, with
/// presence sampled 70 µs after it and 500 µs to the first slot, and slots
/// of 70 µs whose lows are 6 µs for a 1 or a read and 60 µs for a 0. A read
/// samples 12 µs into the slot.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Slots {
    pub(crate) reset_low: Time,
    pub(crate) presence: Time,
    pub(crate) reset_high: Time,
    pub(crate) slot: Time,
    pub(crate) low_1: Time,
    pub(crate) low_0: Time,
    pub(crate) sample: Time,
}

pub(crate) const SLOTS: Slots = Slots {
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
pub(crate) struct Controller {
    pub(crate) cx: TaskCx,
    pub(crate) driver: DriverId,
    pub(crate) dq: NetId,
    pub(crate) slots: Slots,
}

impl Controller {
    pub(crate) fn on(sim: &mut Sim, dq: NetId) -> Controller {
        let pull_up = sim.add_driver(dq);
        sim.drive(pull_up, Drive::PullUp);
        Controller { cx: sim.cx(), driver: sim.add_driver(dq), dq, slots: SLOTS }
    }

    pub(crate) fn low(self, low: bool) {
        self.cx.drive(self.driver, if low { Drive::Low } else { Drive::HighZ });
    }

    /// A reset.
    ///
    /// Returns the level of DQ where the presence pulse is sampled.
    pub(crate) async fn reset(self) -> Level {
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
    pub(crate) async fn write_bit(self, bit: bool) {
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
    pub(crate) async fn read_bit(self) -> Level {
        let s = self.slots;
        self.low(true);
        self.cx.delay(s.low_1).await;
        self.low(false);
        self.cx.delay(s.sample - s.low_1).await;
        let level = self.cx.level(self.dq);
        self.cx.delay(s.slot - s.sample).await;
        level
    }

    pub(crate) async fn write(self, byte: u8) {
        for bit in 0..8 {
            self.write_bit(byte >> bit & 1 != 0).await;
        }
    }

    pub(crate) async fn read(self) -> u8 {
        let mut byte = 0;
        for bit in 0..8 {
            let level = self.read_bit().await;
            byte |= u8::from(level.bit().expect("DQ is 0 or 1")) << bit;
        }
        byte
    }
}
