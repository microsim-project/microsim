//! A controller for tests: a bench that stands in for a microcontroller
//! on the bus.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time};

use super::Pins;

/// A quarter of the period of SCL, unless a test says otherwise: 100 kHz,
/// within the Fast-mode limits of UM10204 rev 7 table 11. Not within
/// Standard-mode's, as a START is held for only a quarter.
pub const QUARTER: Time = Time::from_ps(2_500_000);

/// The controller of the bus, with open-drain outputs on SCL and SDA.
///
/// It makes the bit and byte timing of UM10204 rev 7 sections 3.1.3 to 3.1.6
/// from quarters of the period of SCL. A target that holds SCL low
/// stretches the clock (section 3.1.9): the quarter after SCL is let go
/// counts from when it reads high.
#[derive(Clone, Copy)]
pub struct Controller {
    /// The task the controller acts in.
    pub cx: TaskCx,
    /// Its driver on SCL.
    pub scl: DriverId,
    /// Its driver on SDA.
    pub sda: DriverId,
    /// SCL, which it reads back.
    pub scl_net: NetId,
    /// SDA, which it reads back.
    pub sda_net: NetId,
    /// A quarter of the period of SCL.
    pub quarter: Time,
}

/// Drive an open-drain output: low, or let the pull-up have it.
fn open_drain(high: bool) -> Drive {
    if high { Drive::HighZ } else { Drive::Low }
}

impl Controller {
    /// Put pull-ups on the bus, and a controller that leaves it idle.
    pub fn on(sim: &mut Builder, pins: Pins) -> Controller {
        for net in [pins.scl, pins.sda] {
            let pull_up = sim.add_driver(net, Electrical::PLACEHOLDER);
            sim.drive(pull_up, Drive::PullUp);
        }
        Controller {
            cx: sim.cx(),
            scl: sim.add_driver(pins.scl, Electrical::PLACEHOLDER),
            sda: sim.add_driver(pins.sda, Electrical::PLACEHOLDER),
            scl_net: pins.scl,
            sda_net: pins.sda,
            quarter: QUARTER,
        }
    }

    /// Wait a quarter of the period of SCL.
    pub async fn wait(self) {
        self.cx.delay(self.quarter).await;
    }

    /// Pull SCL low, or let it go high.
    pub fn scl(self, high: bool) {
        self.cx.drive(self.scl, open_drain(high));
    }

    /// Let SCL go, and wait until it reads high: a target may hold it low.
    pub async fn release_scl(self) {
        self.scl(true);
        while self.cx.level(self.scl_net) == Level::Low {
            self.cx.changed(self.scl_net).await;
        }
    }

    /// Pull SDA low, or let it go high.
    pub fn sda(self, high: bool) {
        self.cx.drive(self.sda, open_drain(high));
    }

    /// A START, or a repeated START from the end of a byte.
    pub async fn start(self) {
        self.sda(true);
        self.wait().await;
        self.release_scl().await;
        self.wait().await;
        self.sda(false);
        self.wait().await;
        self.scl(false);
        self.wait().await;
    }

    /// A STOP, from the end of a byte.
    pub async fn stop(self) {
        self.sda(false);
        self.wait().await;
        self.release_scl().await;
        self.wait().await;
        self.sda(true);
        self.wait().await;
    }

    /// One clock with `bit` on SDA. Returns the level of SDA in the middle
    /// of the clock's high time.
    pub async fn clock(self, bit: bool) -> Level {
        self.sda(bit);
        self.wait().await;
        self.release_scl().await;
        self.wait().await;
        let level = self.cx.level(self.sda_net);
        self.wait().await;
        self.scl(false);
        self.wait().await;
        level
    }

    /// Send a byte. Returns whether the target acknowledged it.
    pub async fn send(self, byte: u8) -> bool {
        for bit in (0..8).rev() {
            self.clock(byte >> bit & 1 != 0).await;
        }
        self.clock(true).await == Level::Low
    }

    /// Take a byte, and acknowledge it or not.
    pub async fn receive(self, acknowledge: bool) -> u8 {
        let levels = self.receive_levels(acknowledge).await;
        levels
            .into_iter()
            .fold(0, |byte, level| byte << 1 | u8::from(level.bit().expect("SDA is 0 or 1")))
    }

    /// Take a byte as the levels of its bits, the most significant first,
    /// and acknowledge it or not.
    pub async fn receive_levels(self, acknowledge: bool) -> [Level; 8] {
        let mut levels = [Level::Floating; 8];
        for level in &mut levels {
            *level = self.clock(true).await;
        }
        self.clock(!acknowledge).await;
        levels
    }

    /// Take `count` bytes, acknowledging all but the last, then STOP.
    pub async fn receive_all(self, count: usize) -> Vec<u8> {
        let mut bytes = Vec::new();
        for left in (0..count).rev() {
            bytes.push(self.receive(left > 0).await);
        }
        self.stop().await;
        bytes
    }
}
