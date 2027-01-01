//! What the RADIO does from a START in the RXIDLE state to the END.
//!
//! It looks for the addresses in all that is sent on its channel since the
//! START, and then takes the packet that follows one.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::air::Transmission;
use microsim_core::sim::{Time, first};

use super::packet::{Coder, Format, Mode};
use super::{ADDRESS, Operation, PAYLOAD, RadioCx, Reception, act, byte_write};
use crate::interface::Refused;

/// Section 6.20.15.5: the typical sensitivity, in dBm.
fn sensitivity(mode: Mode, logical: u32) -> i32 {
    // "When ADDR[1...7] are used for receiver address correlation, the typical
    // sensitivity for this mode is degraded by 3 dB."
    let degraded = if logical > 0 { 3 } else { 0 };
    match mode {
        Mode::Nrf1M => -93 + degraded,
        Mode::Nrf2M => -89 + degraded,
        Mode::Ble1M => -95,
        Mode::Ble2M => -92,
    }
}

/// How much above the sensitivity a signal has to be to be received for sure,
/// in dB: PRFCR in section 6.20.15.4, by which the power of a sender varies.
const MARGIN: i32 = 4;

/// PRX,MAX, in dBm.
const STRONGEST: i32 = 0;

/// How far the receiver has listened to a transmission.
struct Ear {
    /// Where the transmission is among those of the air.
    place: usize,
    run: usize,
    /// The bit of the run after the last it has heard.
    bit: usize,
    /// The bits it has heard without a gap, the last of them highest, and how
    /// many there are.
    heard: u64,
    count: u32,
}

impl Ear {
    /// The last `count` bits, if it has heard that many.
    fn last(&self, count: u32) -> Option<u64> {
        (self.count >= count).then(|| self.heard >> (64 - count))
    }
}

/// An address that the receiver has heard.
struct Found {
    logical: u32,
    /// The transmission after it.
    signal: Signal,
}

/// Listen on for an address of `format` in `sent`.
fn listen(
    ear: &mut Ear,
    sent: &Transmission,
    format: &Format,
    since: Time,
    bus: &mut BusCx,
) -> Result<Option<Found>, Refused> {
    while let Some(run) = sent.runs.get(ear.run) {
        while ear.bit < run.count() {
            let bit = ear.bit;
            ear.bit += 1;
            if run.time_of(bit) < since {
                continue;
            }
            ear.heard = ear.heard >> 1 | u64::from(run.bit(bit)) << 63;
            ear.count = (ear.count + 1).min(64);
            let is_heard = |logical: &u32| {
                let address = format.address(*logical);
                ear.last(address.count) == Some(address.bits)
            };
            let Some(logical) = format.listens_to().find(is_heard) else { continue };
            let power = bus.air().received(sent, bus.component());
            let weakest = sensitivity(format.mode, logical);
            if power < weakest {
                continue;
            }
            if sent.carrier.modulation != format.carrier().modulation {
                return Err(Refused::Unmodelled("receiving another modulation than the RADIO's"));
            }
            if !(weakest + MARGIN..=STRONGEST).contains(&power) {
                let by = if power > STRONGEST {
                    "the RADIO, above its maximum received signal strength,"
                } else {
                    "the RADIO, close to its sensitivity,"
                };
                bus.report(Finding::reception(bus.time(), by));
            }
            let address = format.address(logical);
            let all = ear.last(address.count + format.preamble);
            if all != Some(address.bits << format.preamble | format.preamble_bits(address)) {
                bus.report(Finding::reception(
                    bus.time(),
                    "the RADIO, without the whole preamble,",
                ));
            }
            return Ok(Some(Found {
                logical,
                signal: Signal { place: ear.place, run: ear.run, bit: ear.bit },
            }));
        }
        if sent.runs.len() == ear.run + 1 {
            break;
        }
        *ear = Ear { place: ear.place, run: ear.run + 1, bit: 0, heard: 0, count: 0 };
    }
    Ok(None)
}

/// Wait for one of the addresses of `format`, in what is sent from `since` on.
async fn find(cx: &RadioCx, format: &Format, since: Time) -> Found {
    let mut ears: Vec<Ear> = Vec::new();
    let mut looked = since;
    loop {
        let mut found = None;
        act(cx, |_, io| {
            let (air, now, me) = (io.bus.air(), io.bus.time(), io.bus.component());
            let carrier = format.carrier();
            // What ended since is there too.
            let from = Time::from_ps(looked.as_ps().saturating_sub(1));
            looked = now;
            for (place, sent) in air.during(from, now + Time::from_ps(1)) {
                let is_heard = sent.from != me
                    && sent.carrier.frequency == carrier.frequency
                    && sent.carrier.rate == carrier.rate;
                if !is_heard {
                    continue;
                }
                let known = ears.iter().position(|ear| ear.place == place);
                let known = known.unwrap_or_else(|| {
                    ears.push(Ear { place, run: 0, bit: 0, heard: 0, count: 0 });
                    ears.len() - 1
                });
                found = listen(&mut ears[known], sent, format, since, io.bus)?;
                if found.is_some() {
                    break;
                }
            }
            Ok(())
        });
        if let Some(found) = found {
            return found;
        }
        cx.air_changed().await;
    }
}

/// The place of the next bit in what is on the air.
struct Signal {
    place: usize,
    run: usize,
    bit: usize,
}

/// What a signal has for the receiver.
enum Heard {
    /// The next bit, and when it ended.
    Bit(bool, Time),
    /// Nothing so far.
    Nothing,
    /// The signal has a gap here, or ends.
    Lost,
}

impl Signal {
    fn next(&mut self, sent: &Transmission) -> Heard {
        let run = &sent.runs[self.run];
        if self.bit < run.count() {
            self.bit += 1;
            return Heard::Bit(run.bit(self.bit - 1), run.time_of(self.bit));
        }
        if sent.end.is_some() || sent.runs.len() > self.run + 1 {
            return Heard::Lost;
        }
        Heard::Nothing
    }
}

/// Takes the bits of a packet.
struct Receiver<'a> {
    cx: &'a RadioCx,
    /// What it hears. Without it, it reads noise.
    signal: Option<Signal>,
    /// The cycles of a bit.
    length: u64,
    /// The cycle at which the last bit ended.
    cycle: u64,
}

impl Receiver<'_> {
    async fn bit(&mut self) -> bool {
        while let Some(signal) = &mut self.signal {
            let (heard, cycle) = self.cx.access(|_, bus| {
                let heard = signal.next(&bus.air().transmissions()[signal.place]);
                let cycle = match heard {
                    Heard::Bit(_, end) => bus.clock.edge_at_or_after(end),
                    _ => 0,
                };
                (heard, cycle)
            });
            // A sender adds its bits at most eight at once. Its clock may be
            // slower than this one.
            let latest = self.cycle + 9 * self.length;
            match heard {
                Heard::Bit(bit, _) => {
                    self.cycle = cycle;
                    return bit;
                }
                Heard::Nothing if self.cx.now() < latest => {
                    first([self.cx.air_changed(), self.cx.until(latest)]).await;
                }
                Heard::Nothing | Heard::Lost => self.signal = None,
            }
        }
        self.cycle += self.length;
        self.cx.until(self.cycle).await;
        self.cx.regs(|block| block.model.noise.draw() & 1 == 1)
    }

    /// The next `count` bits, out of the whitening. They belong to the CRC's
    /// data if `is_data`.
    async fn bits(&mut self, coder: &mut Coder, count: u32, is_data: bool) -> u8 {
        let mut bits = 0;
        for place in 0..count {
            let bit = self.bit().await;
            let bit = coder.whiten(bit);
            if is_data {
                coder.crc.add(bit);
            }
            bits |= u8::from(bit) << place;
        }
        bits
    }
}

/// Wait for a packet of `operation`, and write it to the RAM as it comes.
pub(super) async fn receive(cx: &RadioCx, operation: Operation) {
    let Operation { format, time, .. } = operation;
    let Found { logical, signal } = find(cx, &format, time).await;
    let heard = signal.place;
    let found = cx.access(|_, bus| bus.time());
    act(cx, |radio, io| {
        radio.rxmatch = logical;
        io.event(ADDRESS);
        Ok(())
    });

    let mut coder = format.coder(format.address(logical));
    let mut receiver =
        Receiver { cx, signal: Some(signal), length: format.mode.bit(), cycle: cx.now() };
    let mut place = format.pointer();
    let mut length = 0;
    let fields = [
        (format.s0 > 0, format.s0),
        (format.length > 0, format.length),
        (format.has_s1, format.s1),
    ];
    for (n, (is_stored, count)) in fields.into_iter().enumerate() {
        if !is_stored {
            continue;
        }
        let field = format.ordered(receiver.bits(&mut coder, count, true).await, count);
        byte_write(cx, &mut place, field).await;
        if n == 1 {
            length = field;
        }
    }
    let (count, is_truncated) = format.payload(length);
    for _ in 0..count {
        let byte = format.ordered(receiver.bits(&mut coder, 8, true).await, 8);
        byte_write(cx, &mut place, byte).await;
    }
    act(cx, |radio, io| {
        radio.is_truncated = is_truncated;
        io.event(PAYLOAD);
        Ok(())
    });

    let computed = coder.crc.value;
    let mut crc = 0;
    for _ in 0..format.crc_bytes() {
        let bits = receiver.bits(&mut coder, 8, false).await;
        crc = crc << 8 | u32::from(bits.reverse_bits());
    }
    act(cx, |radio, io| {
        let (air, me) = (io.bus.air(), io.bus.component());
        let mut others = air.during(found, io.bus.time());
        if others.any(|(place, sent)| place != heard && sent.from != me) {
            return Err(Refused::Unmodelled("receiving while two radios send"));
        }
        radio.end(io, Some(Reception { crc, is_intact: crc == computed }))
    });
}
