//! A radio of the test bench, which sends whatever bits a test gives it.
//!
//! What a chip sends needs no radio to hear it: it is in
//! [`Sim::air`](microsim_core::sim::Sim::air).

use microsim_core::ComponentId;
use microsim_core::sim::air::Carrier;
use microsim_core::sim::{Sim, Time};

/// Bits in the order in which they go on the air.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Bits(pub Vec<bool>);

impl Bits {
    pub fn new() -> Bits {
        Bits::default()
    }

    /// Add the lowest `count` bits of `value`, the lowest first.
    #[must_use]
    pub fn low_first(mut self, value: u64, count: u32) -> Bits {
        self.0.extend((0..count).map(|bit| value >> bit & 1 == 1));
        self
    }

    /// Add the lowest `count` bits of `value`, the highest of them first.
    #[must_use]
    pub fn high_first(mut self, value: u64, count: u32) -> Bits {
        self.0.extend((0..count).rev().map(|bit| value >> bit & 1 == 1));
        self
    }

    /// The bits from `from` on as bytes, whose lowest bits come first. Bits
    /// that do not fill a byte are left out.
    pub fn bytes(&self, from: usize) -> Vec<u8> {
        let (bytes, _) = self.0[from..].as_chunks::<8>();
        bytes
            .iter()
            .map(|bits| bits.iter().rev().fold(0, |byte, &bit| byte << 1 | u8::from(bit)))
            .collect()
    }
}

/// A radio.
///
/// ```
/// # use microsim_core::sim::{Sim, Time, air::{Carrier, Modulation}};
/// # use microsim_core::units::Frequency;
/// # use microsim_devices::radio::{Bits, Radio};
/// let mut sim = Sim::new();
/// let radio = Radio::new(&mut sim, "TX");
/// let carrier = Carrier {
///     frequency: Frequency::from_mhz(2_402),
///     power: 0,
///     modulation: Modulation::Gfsk { deviation: Frequency::from_khz(250) },
///     rate: Frequency::from_mhz(1),
/// };
/// radio.send(&mut sim, Time::from_us(10), carrier, &Bits::new().low_first(0xAA, 8));
/// sim.run_until(Time::from_us(20))?;
/// assert_eq!(sim.air().transmissions()[0].end, Some(Time::from_us(18)));
/// # Ok::<(), microsim_core::Fault>(())
/// ```
#[derive(Clone, Copy, Debug)]
pub struct Radio {
    component: ComponentId,
}

impl Radio {
    /// A radio that the simulation calls `name`.
    pub fn new(sim: &mut Sim, name: &str) -> Radio {
        Radio { component: sim.component_add(name, None) }
    }

    /// What [`Sim::air_loss_set`] knows it by.
    pub fn component(&self) -> ComponentId {
        self.component
    }

    /// Put `carrier` on the air at `at`, send `bits` on it, and take it off.
    ///
    /// # Panics
    ///
    /// The run panics if the radio is still sending then, as it sends one thing
    /// at a time.
    pub fn send(&self, sim: &mut Sim, at: Time, carrier: Carrier, bits: &Bits) {
        let bits = bits.0.clone();
        let rate = u128::from(carrier.rate.as_hz());
        sim.build(self.component).spawn(move |cx| async move {
            cx.until(at).await;
            cx.air_start(carrier);
            let mut sent = 0;
            for byte in bits.chunks(8) {
                let from = cx.now();
                sent += byte.len();
                let ps = sent as u128 * 1_000_000_000_000 / rate;
                cx.until(at + Time::from_ps(ps as u64)).await;
                let value = byte.iter().rev().fold(0, |value, &bit| value << 1 | u8::from(bit));
                cx.air_send(value, byte.len() as u32, from);
            }
            cx.air_end();
        });
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::air::Modulation;
    use microsim_core::units::Frequency;

    use super::*;

    #[test]
    fn bits_go_in_with_the_lowest_or_the_highest_first() {
        let bits = Bits::new().low_first(0b001, 3).high_first(0b001, 3);
        assert_eq!(bits.0, [true, false, false, false, false, true]);
    }

    #[test]
    fn the_bytes_of_bits_have_the_first_bit_lowest() {
        let bits = Bits::new().low_first(1, 1).low_first(0x1234, 16).low_first(0, 3);
        assert_eq!(bits.bytes(1), [0x34, 0x12]);
    }

    #[test]
    fn a_radio_sends_its_bits_at_the_rate_of_the_carrier() {
        let mut sim = Sim::new();
        let radio = Radio::new(&mut sim, "TX");
        let carrier = Carrier {
            frequency: Frequency::from_mhz(2_480),
            power: -20,
            modulation: Modulation::Gfsk { deviation: Frequency::from_khz(500) },
            rate: Frequency::from_mhz(2),
        };
        let bits = Bits::new().low_first(0x5A3, 11);
        for at in [1, 100] {
            radio.send(&mut sim, Time::from_us(at), carrier, &bits);
        }
        sim.run_until(Time::from_us(200)).unwrap();
        let [first, second] = sim.air().transmissions() else { panic!("two were sent") };
        assert_eq!((first.from, first.carrier), (radio.component(), carrier));
        assert_eq!((first.start, first.end), (Time::from_us(1), Some(Time::from_ns(6_500))));
        assert_eq!((first.runs[0].bytes(), first.runs[0].count()), (&[0xA3, 0x05][..], 11));
        assert_eq!(second.start, Time::from_us(100));
    }
}
