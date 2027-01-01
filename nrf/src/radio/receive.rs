//! What the RADIO does from a START in the RXIDLE state to the END.
//!
//! It looks for the addresses in all that is sent on its channel since the
//! START, and then takes the packet that follows one.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::air::Transmission;
use microsim_core::sim::{Time, first};

use super::link::{self, Quality};
use super::packet::{Coder, Format, Mode};
use super::{Operation, PAYLOAD, RadioCx, Reception, act, byte_write};
use crate::interface::Refused;

/// The bytes of a device address, which are the first of the payload.
const DEVICE: usize = 6;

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
            let (air, me) = (bus.air(), bus.component());
            let address = format.address(logical);
            let begun = run.time_of(ear.bit - address.count as usize);
            let heard = [
                link::strength(air, sent, me, format.mode, logical),
                link::clarity(air, sent, me, format.mode, (begun, run.time_of(ear.bit))),
            ];
            if heard.contains(&Quality::Lost) {
                continue;
            }
            if sent.carrier.modulation != format.carrier().modulation {
                return Err(Refused::Unmodelled("receiving another modulation than the RADIO's"));
            }
            let lucky = heard.into_iter().filter_map(|heard| match heard {
                Quality::Lucky(why) => Some(why),
                _ => None,
            });
            lucky.for_each(|why| bus.report(Finding::reception(bus.time(), why)));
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
    /// The next bit, when it began and when it ended.
    Bit(bool, Time, Time),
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
            let [begun, ended] = [self.bit - 1, self.bit].map(|bit| run.time_of(bit));
            return Heard::Bit(run.bit(self.bit - 1), begun, ended);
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
    mode: Mode,
    /// The cycle at which the last bit ended.
    cycle: u64,
    /// Why it is luck that it takes the bits, if it is.
    luck: Option<&'static str>,
}

impl Receiver<'_> {
    async fn bit(&mut self) -> bool {
        while let Some(signal) = &mut self.signal {
            let (heard, quality, cycle) = self.cx.access(|_, bus| {
                let (air, me) = (bus.air(), bus.component());
                let sent = &air.transmissions()[signal.place];
                let heard = signal.next(sent);
                let Heard::Bit(_, begun, ended) = heard else { return (heard, Quality::Lost, 0) };
                let quality = link::clarity(air, sent, me, self.mode, (begun, ended));
                (heard, quality, bus.clock.edge_at_or_after(ended))
            });
            // A sender adds its bits at most eight at once. Its clock may be
            // slower than this one.
            let latest = self.cycle + 9 * self.mode.bit();
            match heard {
                Heard::Bit(bit, ..) => {
                    self.cycle = cycle;
                    match quality {
                        Quality::Good => {}
                        Quality::Lucky(why) => self.luck = Some(why),
                        Quality::Lost => return self.noise(),
                    }
                    return bit;
                }
                Heard::Nothing if self.cx.now() < latest => {
                    first([self.cx.air_changed(), self.cx.until(latest)]).await;
                }
                Heard::Nothing | Heard::Lost => self.signal = None,
            }
        }
        self.cycle += self.mode.bit();
        self.cx.until(self.cycle).await;
        self.noise()
    }

    fn noise(&self) -> bool {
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
    act(cx, |radio, io| {
        radio.rxmatch = logical;
        radio.address_pass(io);
        Ok(())
    });

    let mut coder = format.coder(format.address(logical));
    let mut receiver =
        Receiver { cx, signal: Some(signal), mode: format.mode, cycle: cx.now(), luck: None };
    let mut place = format.pointer();
    let (mut s0, mut length) = (0, 0);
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
        match n {
            0 => s0 = field,
            1 => length = field,
            _ => {}
        }
    }
    let (count, is_truncated) = format.payload(length);
    let mut device = [0; 8];
    for n in 0..count {
        let byte = format.ordered(receiver.bits(&mut coder, 8, true).await, 8);
        byte_write(cx, &mut place, byte).await;
        if let Some(part) = device[..DEVICE].get_mut(n as usize) {
            *part = byte;
        }
        if n as usize + 1 == DEVICE {
            let device = u64::from_le_bytes(device);
            act(cx, |radio, io| {
                radio.device_match(io, Some((device, s0 >> 6 & 1 == 1)));
                Ok(())
            });
        }
    }
    act(cx, |radio, io| {
        if (count as usize) < DEVICE {
            radio.device_match(io, None);
        }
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
        if let Some(why) = receiver.luck {
            io.bus.report(Finding::reception(io.bus.time(), why));
        }
        radio.end(io, Some(Reception { crc, is_intact: crc == computed }))
    });
}
