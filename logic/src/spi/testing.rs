//! A controller for tests: a bench that stands in for a microcontroller on
//! the bus.

use microsim_core::sim::net::{Drive, DriverId, Level, Resistances};
use microsim_core::sim::{Builder, Sim, TaskCx, Time};

use super::Pins;

/// How long the controller holds each level of the clock, unless a test
/// says otherwise: 5 MHz.
pub const HALF: Time = Time::from_ns(100);

/// The controller of the bus, in SPI mode 0 or 3.
#[derive(Clone, Copy)]
pub struct Controller {
    /// The task the controller acts in.
    pub cx: TaskCx,
    /// The bus.
    pub pins: Pins,
    /// Its driver on /CS.
    pub cs: DriverId,
    /// Its driver on CLK.
    pub clk: DriverId,
    /// Its driver on DI.
    pub di: DriverId,
    /// How long it holds each level of the clock.
    pub half: Time,
    /// SPI mode 3, where the clock idles high, rather than mode 0.
    pub mode_3: bool,
}

impl Controller {
    /// A controller in SPI mode 0 that holds /CS high and CLK and DI low.
    pub fn on(sim: &mut Builder, pins: Pins) -> Controller {
        let controller = Controller {
            cx: sim.cx(),
            pins,
            cs: sim.add_driver(pins.cs, Resistances::PLACEHOLDER),
            clk: sim.add_driver(pins.clk, Resistances::PLACEHOLDER),
            di: sim.add_driver(pins.di, Resistances::PLACEHOLDER),
            half: HALF,
            mode_3: false,
        };
        sim.drive(controller.cs, Drive::High);
        sim.drive(controller.clk, Drive::Low);
        sim.drive(controller.di, Drive::Low);
        controller
    }

    /// The same controller in SPI mode 3. Call it before the run starts.
    pub fn in_mode_3(self, sim: &mut Sim) -> Controller {
        sim.drive(self.clk, Drive::High);
        Controller { mode_3: true, ..self }
    }

    /// Select the part: /CS low after a while.
    pub async fn select(self) {
        self.cx.delay(HALF).await;
        self.cx.drive(self.cs, Drive::Low);
    }

    /// Deselect the part: /CS high, then a while before anything else.
    pub async fn deselect(self) {
        self.cx.delay(self.half).await;
        self.cx.drive(self.cs, Drive::High);
        self.cx.delay(HALF).await;
    }

    /// One clock cycle with `bit` on DI.
    ///
    /// Returns what DO shows at the rising edge.
    pub async fn clock(self, bit: bool) -> Level {
        if self.mode_3 {
            self.cx.drive(self.clk, Drive::Low);
        }
        self.cx.drive(self.di, if bit { Drive::High } else { Drive::Low });
        self.cx.delay(self.half).await;
        self.cx.drive(self.clk, Drive::High);
        let level = self.cx.level(self.pins.r#do);
        self.cx.delay(self.half).await;
        if !self.mode_3 {
            self.cx.drive(self.clk, Drive::Low);
        }
        level
    }

    /// Clock `bytes` out on DI, the most significant bit first.
    pub async fn send(self, bytes: &[u8]) {
        for byte in bytes {
            for bit in (0..8).rev() {
                self.clock(byte >> bit & 1 != 0).await;
            }
        }
    }

    /// The next byte on DO.
    ///
    /// `None` if DO is not a plain 0 or 1 at one of its bits.
    pub async fn receive(self) -> Option<u8> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.clock(false).await.bit()?);
        }
        Some(byte)
    }

    /// One whole transfer: what the part answers to `bytes` with, for
    /// `count` bytes.
    pub async fn ask(self, bytes: &[u8], count: usize) -> Vec<Option<u8>> {
        self.select().await;
        self.send(bytes).await;
        let mut answer = Vec::new();
        for _ in 0..count {
            answer.push(self.receive().await);
        }
        self.deselect().await;
        answer
    }
}
