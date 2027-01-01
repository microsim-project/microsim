//! A controller for tests: a bench that stands in for a microcontroller on the
//! bus.

use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::sim::{Builder, TaskCx, Time};

use super::{Edge, Format, Pins};

/// How long the controller holds each level of SCK, unless a test says
/// otherwise: about 1.5 MHz, that of 48 kHz with 32 bits in a frame.
pub const HALF: Time = Time::from_ns(326);

/// The controller of the bus, which makes SCK and WS.
#[derive(Clone, Copy)]
pub struct Controller {
    /// The task the controller acts in.
    pub cx: TaskCx,
    /// The bus.
    pub pins: Pins,
    /// Its driver on SCK.
    pub sck: DriverId,
    /// Its driver on WS.
    pub ws: DriverId,
    /// Its driver on SD.
    pub sd: DriverId,
    /// What its frames look like.
    pub format: Format,
    /// How long it holds each level of SCK.
    pub half: Time,
}

impl Controller {
    /// A controller that holds SCK at the level before an edge at which the
    /// lines change, and WS inactive.
    pub fn on(sim: &mut Builder, pins: Pins, format: Format) -> Controller {
        let controller = Controller {
            cx: sim.cx(),
            pins,
            sck: sim.driver_add(pins.sck, Electrical::PLACEHOLDER),
            ws: sim.driver_add(pins.ws, Electrical::PLACEHOLDER),
            sd: sim.driver_add(pins.sd, Electrical::PLACEHOLDER),
            format,
            half: HALF,
        };
        sim.drive(controller.sck, level(format.sampling == Edge::Rising));
        sim.drive(controller.ws, level(!format.sync.active_high));
        controller
    }

    /// One cycle of SCK, with WS `active` and `sd` on SD.
    ///
    /// Returns what SD shows at the edge that samples, if it is a plain 0 or 1.
    pub async fn clock(self, active: bool, sd: Drive) -> Option<bool> {
        let sampling = self.format.sampling == Edge::Rising;
        self.cx.drive(self.sck, level(!sampling));
        self.cx.drive(self.ws, level(active == self.format.sync.active_high));
        self.cx.drive(self.sd, sd);
        self.cx.delay(self.half).await;
        self.cx.drive(self.sck, level(sampling));
        let bit = self.cx.level(self.pins.sd).bit();
        self.cx.delay(self.half).await;
        bit
    }

    /// The cycles before the first frame, which let the other side see it
    /// start.
    pub async fn lead_in(self) {
        self.clock(false, Drive::HighZ).await;
        if self.format.sync.early {
            self.clock(true, Drive::HighZ).await;
        }
    }

    /// A whole frame with `samples` in its slots. SD is low in the bits without
    /// one.
    pub async fn send(self, samples: &[u32]) {
        for bit in 0..self.format.bits {
            let sent = self.at(bit).and_then(|(slot, bit)| {
                Some(samples.get(slot as usize)? >> self.format.weight(bit) & 1 != 0)
            });
            self.clock(self.is_active(bit), level(sent == Some(true))).await;
        }
    }

    /// A whole frame in which the other side sends: the sample of each slot, or
    /// `None` if SD was not a plain 0 or 1 at one of its bits.
    pub async fn receive(self) -> Vec<Option<u32>> {
        let mut samples = vec![Some(0); self.format.slots as usize];
        for bit in 0..self.format.bits {
            let sd = self.clock(self.is_active(bit), Drive::HighZ).await;
            if let Some((slot, bit)) = self.at(bit) {
                let sample = &mut samples[slot as usize];
                *sample = sample
                    .zip(sd)
                    .map(|(sample, sd)| sample | u32::from(sd) << self.format.weight(bit));
            }
        }
        samples
    }

    /// Whether WS is active in a bit of the frame.
    fn is_active(self, bit: u32) -> bool {
        let Format { bits, sync, .. } = self.format;
        (bit + u32::from(sync.early)) % bits < sync.length
    }

    /// The slot of a bit of the frame, and which of its sample's it is.
    fn at(self, bit: u32) -> Option<(u32, u32)> {
        let half = self.format.sync.length;
        let second = self.format.sync.sides && bit >= half;
        let bit = if second { bit - half } else { bit };
        self.format.at(super::Place { second, bit })
    }
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}
