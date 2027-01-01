//! How well the RADIO hears a signal: its sensitivity, what it bears of other
//! signals, and its signal strength indicator.
//!
//! 4413_417 v1.11 sections 6.20.15.5 and 6.20.15.6 give where a receiver loses
//! a thousandth of the bits. Here it takes all of them down to there and none
//! below. A signal that is not better than that by the accuracy of a sender's
//! power is received by luck.
//!
//! Each interfering signal is judged by itself, and by the numbers for one of
//! the receiver's modulation, as there are no others. For an offset between two
//! of the document's, the one closer to the channel counts. The document gives
//! no frequency for the image, where interference does more harm, so that has
//! no model.

use microsim_core::ComponentId;
use microsim_core::sim::Time;
use microsim_core::sim::air::{Air, Transmission};
use microsim_core::units::Frequency;

use super::packet::Mode;

/// PRFCR in section 6.20.15.4: by how much the power of a sender may be off, in
/// dB.
const ACCURACY: i32 = 4;

/// PRX,MAX, in dBm.
const STRONGEST: i32 = 0;

/// RSSISETTLE.
const SETTLING: Time = Time::from_us(15);

/// RSSISAMPLE on a channel without a signal, where an nRF52840-QIAA-D had 99 to
/// 103.
const QUIET: u32 = 100;

/// The range of RSSIACC, in dBm.
const ACCURATE: std::ops::RangeInclusive<i32> = -90..=-20;

/// How a receiver takes a signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Quality {
    Good,
    /// It may lose some, for this reason.
    Lucky(&'static str),
    Lost,
}

impl Quality {
    /// That of a signal that is better than needed by `margin` dB.
    fn of(margin: i32, why: &'static str) -> Quality {
        match margin {
            ..0 => Quality::Lost,
            0..ACCURACY => Quality::Lucky(why),
            _ => Quality::Good,
        }
    }
}

/// The typical sensitivity, in dBm.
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

/// By how much a signal has to be stronger than one whose frequency is `offset`
/// MHz above its own, in dB. The 6.8 dB of Ble_2Mbit are 7 here.
fn selectivity(mode: Mode, offset: i64) -> i32 {
    match (mode, offset) {
        (Mode::Nrf1M, 0) => 9,
        (Mode::Nrf1M, -1) => -2,
        (Mode::Nrf1M, 1) => -10,
        (Mode::Nrf1M, -2) => -19,
        (Mode::Nrf1M, 2) => -42,
        (Mode::Nrf1M, -5..=-3) => -38,
        (Mode::Nrf1M, 3..=5) => -48,
        (Mode::Ble1M, 0) => 6,
        (Mode::Ble1M, -1) => -2,
        (Mode::Ble1M, 1) => -9,
        (Mode::Ble1M, -2) => -22,
        (Mode::Ble1M, 2) => -46,
        (Mode::Nrf1M | Mode::Ble1M, _) => -50,
        (Mode::Nrf2M, -1..=1) => 10,
        (Mode::Nrf2M, -3..=-2) => 6,
        (Mode::Nrf2M, 2..=3) => -19,
        (Mode::Nrf2M, -5..=-4) => -20,
        (Mode::Nrf2M, 4..=5) => -44,
        (Mode::Nrf2M, -11..=11) => -42,
        (Mode::Nrf2M, _) => -52,
        (Mode::Ble2M, -1..=1) => 7,
        (Mode::Ble2M, -3..=3) => -10,
        (Mode::Ble2M, -5..=5) => -45,
        (Mode::Ble2M, _) => -48,
    }
}

/// How strong `sent` is for the receiver `me`, which hears the address
/// `logical` in it.
pub(super) fn strength(
    air: &Air,
    sent: &Transmission,
    me: ComponentId,
    mode: Mode,
    logical: u32,
) -> Quality {
    let power = air.received(sent, me);
    if power > STRONGEST {
        return Quality::Lucky("the RADIO, above its maximum received signal strength,");
    }
    let margin = power - sensitivity(mode, logical);
    Quality::of(margin, "the RADIO, close to its sensitivity,")
}

/// How well the receiver `me` tells `sent` from all else on the air between
/// `from` and `to`.
pub(super) fn clarity(
    air: &Air,
    sent: &Transmission,
    me: ComponentId,
    mode: Mode,
    (from, to): (Time, Time),
) -> Quality {
    let mhz = |sent: &Transmission| (sent.carrier.frequency.as_hz() / 1_000_000) as i64;
    let power = air.received(sent, me);
    let others = air.during(from, to).filter(|(_, other)| ![me, sent.from].contains(&other.from));
    let margins = others.map(|(_, other)| {
        let needed = selectivity(mode, mhz(other) - mhz(sent));
        power - air.received(other, me) - needed
    });
    margins.min().map_or(Quality::Good, |margin| {
        Quality::of(margin, "the RADIO, beside another signal almost too strong,")
    })
}

/// What the indicator of the receiver `me` shows at `now` on the channel
/// `frequency`, and why that is not to be relied on, if it is not. The
/// strongest signal counts.
pub(super) fn rssi(
    air: &Air,
    frequency: Frequency,
    me: ComponentId,
    now: Time,
) -> (u32, Option<&'static str>) {
    let strongest = |from: Time| {
        let sent = air.during(from, now).map(|(_, sent)| sent);
        let sent = sent.filter(|sent| sent.from != me && sent.carrier.frequency == frequency);
        sent.filter(|sent| sent.overlaps(from, from + Time::from_ps(1)))
            .map(|sent| air.received(sent, me))
            .max()
    };
    let at = |before: Time| strongest(Time::from_ps(now.as_ps().saturating_sub(before.as_ps())));
    let Some(power) = at(Time::from_ps(1)) else {
        return (QUIET, Some("the RADIO's RSSI, on a channel without a signal,"));
    };
    let shown = (-power).clamp(0, 127) as u32;
    let why = if at(SETTLING) != Some(power) {
        Some("the RADIO's RSSI, before it had settled,")
    } else if !ACCURATE.contains(&power) {
        Some("the RADIO's RSSI, outside the range in which it is accurate,")
    } else {
        None
    };
    (shown, why)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 4413_417 v1.11 section 6.20.15.6.
    #[test]
    fn the_selectivity_is_that_of_the_document() {
        let documented: [(Mode, &[(i64, i32)]); 4] = [
            (
                Mode::Nrf1M,
                &[
                    (0, 9),
                    (-1, -2),
                    (1, -10),
                    (-2, -19),
                    (2, -42),
                    (-3, -38),
                    (3, -48),
                    (-6, -50),
                    (6, -50),
                    (20, -50),
                ],
            ),
            (
                Mode::Ble1M,
                &[(0, 6), (-1, -2), (1, -9), (-2, -22), (2, -46), (-3, -50), (3, -50), (-9, -50)],
            ),
            (
                Mode::Nrf2M,
                &[
                    (0, 10),
                    (-2, 6),
                    (2, -19),
                    (-4, -20),
                    (4, -44),
                    (-6, -42),
                    (6, -42),
                    (-12, -52),
                    (12, -52),
                ],
            ),
            (Mode::Ble2M, &[(0, 7), (-2, -10), (2, -10), (-4, -45), (4, -45), (-6, -48), (6, -48)]),
        ];
        for (mode, offsets) in documented {
            for &(offset, needed) in offsets {
                assert_eq!(selectivity(mode, offset), needed, "{mode:?} {offset}");
            }
        }
    }

    /// An offset between two of the document's is at least as bad as the one
    /// further out.
    #[test]
    fn interference_does_less_harm_further_from_the_channel() {
        for mode in [Mode::Nrf1M, Mode::Nrf2M, Mode::Ble1M, Mode::Ble2M] {
            for side in [-1, 1] {
                // By the document, Nrf_2Mbit is 2 dB worse at +6 MHz than at
                // +4 MHz.
                let needed = (0..20).map(|offset| selectivity(mode, side * offset));
                let needed: Vec<_> = needed.collect();
                assert!(needed.is_sorted_by(|near, far| *near + 2 >= *far), "{mode:?} {needed:?}");
            }
        }
    }
}
