//! A controller for tests of the serial flash memories, which can use all four
//! data lines.

use microsim_core::ComponentId;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Time};
use microsim_proto::spi::Pins;
use microsim_proto::spi::testing::Controller;

/// A controller that can use all four data lines: IO0 to IO3, which are
/// DI, DO, /WP and /HOLD.
#[derive(Clone, Copy)]
pub struct Wide {
    /// The bench's component, which holds its drivers and tasks.
    pub bench: ComponentId,
    pub controller: Controller,
    /// The controller's drivers on IO0 to IO3.
    pub io: [DriverId; 4],
    pub nets: [NetId; 4],
}

impl Wide {
    /// A controller in SPI mode 0 on `bus`, `wp` and `hold`, in the component
    /// `bench`. It holds /CS high and the clock low, /WP and /HOLD are high,
    /// and it does not drive DO.
    pub fn on(sim: &mut Sim, bench: ComponentId, bus: Pins, [wp, hold]: [NetId; 2]) -> Wide {
        let mut sim = sim.build(bench);
        let controller = Controller::on(&mut sim, bus);
        let nets = [bus.di, bus.r#do, wp, hold];
        let [_, r#do, wp, hold] = nets.map(|net| sim.driver_add(net, Electrical::PLACEHOLDER));
        for driver in [hold, wp] {
            sim.drive(driver, Drive::High);
        }
        Wide { bench, controller, io: [controller.di, r#do, wp, hold], nets }
    }

    /// One clock cycle with four bits on IO3 to IO0, or with none of them
    /// driven. Returns what IO0 to IO3 show at the rising edge.
    pub async fn quad_clock(self, bits: Option<u8>) -> [Level; 4] {
        let Controller { cx, clk, half, mode_3, .. } = self.controller;
        if mode_3 {
            cx.drive(clk, Drive::Low);
        }
        for (n, driver) in self.io.into_iter().enumerate() {
            let drive = match bits {
                Some(bits) if bits >> n & 1 != 0 => Drive::High,
                Some(_) => Drive::Low,
                None => Drive::HighZ,
            };
            cx.drive(driver, drive);
        }
        cx.delay(half).await;
        cx.drive(clk, Drive::High);
        let levels = self.nets.map(|net| cx.level(net));
        cx.delay(half).await;
        if !mode_3 {
            cx.drive(clk, Drive::Low);
        }
        levels
    }

    /// Send bytes on IO3 to IO0, four bits per clock.
    pub async fn quad_send(self, bytes: &[u8]) {
        for byte in bytes {
            self.quad_clock(Some(byte >> 4)).await;
            self.quad_clock(Some(byte & 0xF)).await;
        }
    }

    /// The next byte on IO3 to IO0, or `None` if one of them is not a
    /// plain 0 or 1.
    pub async fn quad_receive(self) -> Option<u8> {
        let mut byte = 0;
        for _ in 0..2 {
            for level in self.quad_clock(None).await.into_iter().rev() {
                byte = byte << 1 | u8::from(level.bit()?);
            }
        }
        Some(byte)
    }

    /// The rest of a Fast Read Quad I/O after its code, if it has one:
    /// the address and mode bits, the four dummy clocks and `count` bytes
    /// of data. Returns the pins during each dummy clock, and the data.
    pub async fn quad_read(
        self,
        address: u32,
        mode: u8,
        count: usize,
    ) -> ([[Level; 4]; 4], Vec<Option<u8>>) {
        let [_, high, middle, low] = address.to_be_bytes();
        self.quad_send(&[high, middle, low, mode]).await;
        let mut dummies = [[Level::Low; 4]; 4];
        for dummy in &mut dummies {
            *dummy = self.quad_clock(None).await;
        }
        let mut data = Vec::new();
        for _ in 0..count {
            data.push(self.quad_receive().await);
        }
        (dummies, data)
    }

    /// One clock with two bits on IO1 and IO0, or none. What they show.
    pub async fn dual_clock(self, bits: Option<u8>) -> [Level; 2] {
        let Controller { cx, clk, half, .. } = self.controller;
        for (n, driver) in self.io[..2].iter().enumerate() {
            let drive = match bits {
                Some(bits) if bits >> n & 1 != 0 => Drive::High,
                Some(_) => Drive::Low,
                None => Drive::HighZ,
            };
            cx.drive(*driver, drive);
        }
        cx.delay(half).await;
        cx.drive(clk, Drive::High);
        let levels = [self.nets[0], self.nets[1]].map(|net| cx.level(net));
        cx.delay(half).await;
        cx.drive(clk, Drive::Low);
        levels
    }

    pub async fn dual_send(self, bytes: &[u8]) {
        for byte in bytes {
            for shift in [6, 4, 2, 0] {
                self.dual_clock(Some(byte >> shift & 0b11)).await;
            }
        }
    }

    pub async fn dual_receive(self) -> Option<u8> {
        let mut byte = 0;
        for _ in 0..4 {
            let [io0, io1] = self.dual_clock(None).await;
            byte = byte << 2 | u8::from(io1.bit()?) << 1 | u8::from(io0.bit()?);
        }
        Some(byte)
    }

    /// End an instruction whose answer came on more lines, with /WP and /HOLD
    /// high.
    pub async fn released(self) {
        self.controller.deselect().await;
        for io in [2, 3] {
            self.controller.cx.drive(self.io[io], Drive::High);
        }
    }

    /// A Fast Read Quad I/O of `count` bytes at `address`.
    pub async fn quad_read_whole(self, address: u32, count: usize) -> Vec<Option<u8>> {
        self.controller.select().await;
        self.controller.send(&[0xEB]).await;
        let (_, data) = self.quad_read(address, 0xF0, count).await;
        self.released().await;
        data
    }

    /// One instruction without an answer.
    pub async fn tell(self, bytes: &[u8]) {
        self.controller.ask(bytes, 0).await;
    }

    /// `bytes` after a Write Enable (06h).
    pub async fn write(self, bytes: &[u8]) {
        self.tell(&[0x06]).await;
        self.tell(bytes).await;
    }

    /// `bytes` after a Write Enable (06h), and until the chip is no longer
    /// busy.
    pub async fn written(self, bytes: &[u8]) {
        self.write(bytes).await;
        self.ready().await;
    }

    /// Wait until BUSY is clear.
    pub async fn ready(self) {
        while self.status().await & 1 != 0 {
            self.controller.cx.delay(Time::from_ms(1)).await;
        }
    }

    /// One byte that the chip answers `bytes` with.
    pub async fn byte(self, bytes: &[u8]) -> Option<u8> {
        self.controller.ask(bytes, 1).await[0]
    }

    /// Status Register-1.
    pub async fn status(self) -> u8 {
        self.byte(&[0x05]).await.expect("it is always read")
    }

    /// `clocks` clocks with the bits of `bytes` on DI, in one instruction.
    pub async fn clocked(self, bytes: &[u8], clocks: usize) {
        self.controller.select().await;
        for clock in 0..clocks {
            self.controller.clock(bytes[clock / 8] >> (7 - clock % 8) & 1 != 0).await;
        }
        self.controller.deselect().await;
    }
}
