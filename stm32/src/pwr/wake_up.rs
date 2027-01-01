//! The wake-up pins of PWR, read while they are enabled.

use std::task::Waker;

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::{Change, Cursor, Level, NetId};

use crate::{Context, Description, Pin};

/// Who reports an unclear input.
pub const BY: &str = "a wake-up pin";

/// A wake-up pin.
#[derive(Clone)]
struct WakeUpPin {
    /// Its bit in PWR's registers.
    bit: u32,
    /// The pin that carries it, if the part's package has one.
    pin: Option<Pin>,
    /// How far the pin has been read, while it is enabled, and the level
    /// there.
    seen: Option<(Cursor, Level)>,
}

impl WakeUpPin {
    /// Whether `level` is the active one of the pin, which `low` has the bit of
    /// if that is the low one. An unclear level is taken for low.
    fn is_active(&self, level: Level, low: u32) -> bool {
        (level == Level::High) != (low >> self.bit & 1 != 0)
    }
}

/// The wake-up pins of a chip.
#[derive(Clone)]
pub struct WakeUpPins(Vec<WakeUpPin>);

impl WakeUpPins {
    /// The pins, each by its bit in PWR's registers, and with the pin of the
    /// package that carries it, if one does.
    pub fn new(pins: impl IntoIterator<Item = (u32, Option<Pin>)>) -> WakeUpPins {
        let pins = pins.into_iter().map(|(bit, pin)| WakeUpPin { bit, pin, seen: None });
        WakeUpPins(pins.collect())
    }

    /// The wake-up pins of `chip`, whose first has the number `first` and bit
    /// 0.
    ///
    /// Panics if a port with one of them is not added yet.
    pub fn of(chip: &Description, first: u32, cx: &Context) -> WakeUpPins {
        WakeUpPins::new(chip.wake_up_pins.iter().map(|(&number, pad)| {
            let input = |pad: &String| {
                let mut name = pad.strip_prefix('P')?.chars();
                let inputs = cx.shared.inputs.get(&name.next()?)?;
                inputs.pads.get(name.as_str().parse::<usize>().ok()?).copied()
            };
            let pin = pad.as_ref().map(|pad| {
                input(pad)
                    .unwrap_or_else(|| panic!("no port before PWR has the wake-up pin on {pad}"))
            });
            (number - first, pin)
        }))
    }

    /// The bits of the pins for which `is` holds.
    fn mask(&self, is: impl Fn(&WakeUpPin) -> bool) -> u32 {
        self.0.iter().filter(|pin| is(pin)).fold(0, |bits, pin| bits | 1 << pin.bit)
    }

    /// The bits of all the pins.
    pub fn bits(&self) -> u32 {
        self.mask(|_| true)
    }

    /// The bits of the pins that the package has no pin for.
    pub fn without_pin(&self) -> u32 {
        self.mask(|pin| pin.pin.is_none())
    }

    /// The bits of the enabled pins at their active level, which is the low one
    /// for the bits of `low`.
    pub fn active(&self, low: u32) -> u32 {
        self.mask(|pin| pin.seen.is_some_and(|(_, level)| pin.is_active(level, low)))
    }

    /// Have the pin of `bit` be carried by `carrier`. Its last one is not
    /// waited for any more.
    pub fn carrier_set(&mut self, bit: u32, carrier: Option<Pin>, first: u64, cx: &mut BusCx) {
        for pin in self.0.iter_mut().filter(|pin| pin.bit == bit) {
            if let Some(old) = pin.pin {
                cx.wait(WaitRequest::Cancel(first + u64::from(bit), WaitFor::Net(old.net)));
            }
            (pin.pin, pin.seen) = (carrier, None);
        }
    }

    /// Enable the pins of `enabled`, and no others.
    pub fn enable(&mut self, enabled: u32, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        for wake_up in &mut self.0 {
            let Some(pin) = wake_up.pin.filter(|_| enabled >> wake_up.bit & 1 != 0) else {
                wake_up.seen = None;
                continue;
            };
            if wake_up.seen.is_none() {
                let level = cx.nets.reading_at(pin.input, now);
                wake_up.seen = Some((cx.nets.reading_cursor(pin.input, now), level));
                if let Some(finding) = Finding::unclear_input(level, pin.net, now, BY) {
                    cx.report(finding);
                }
            }
        }
    }

    /// Read the enabled pins up to now, and give the bits of those that went to
    /// their active level, which is the low one for the bits of `low`.
    pub fn read(&mut self, low: u32, cx: &mut BusCx) -> u32 {
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut went = 0;
        for wake_up in &mut self.0 {
            let (Some(pin), Some((cursor, level))) = (wake_up.pin, &mut wake_up.seen) else {
                continue;
            };
            let changes: Vec<Change> =
                cx.nets.reading_changes_since(pin.input, cursor, now).collect();
            if let Some(last) = changes.last() {
                *level = last.to;
            }
            for Change { time, from, to } in changes {
                if let Some(finding) = Finding::unclear_input(to, pin.net, time, BY) {
                    cx.report(finding);
                }
                if wake_up.is_active(to, low) && !wake_up.is_active(from, low) {
                    went |= 1 << wake_up.bit;
                }
            }
        }
        went
    }

    /// Have the chip poll PWR when an enabled pin changes. The waits have the
    /// numbers from `first` on, by the pins' bits.
    pub fn watch(&self, first: u64, waker: &Waker, cx: &mut BusCx) {
        for wake_up in &self.0 {
            let Some(pin) = wake_up.pin else { continue };
            let (wait, on) = (first + u64::from(wake_up.bit), WaitFor::Net(pin.net));
            cx.wait(WaitRequest::Cancel(wait, on));
            if wake_up.seen.is_some() {
                cx.wait(WaitRequest::Wait(wait, on, waker.clone()));
            }
        }
    }

    /// The nets of the enabled pins, for a PWR that waits for them itself.
    pub fn nets(&self) -> impl Iterator<Item = NetId> {
        let enabled = self.0.iter().filter(|pin| pin.seen.is_some());
        enabled.filter_map(|pin| pin.pin).map(|pin| pin.net)
    }

    /// Disable all the pins.
    pub fn clear(&mut self) {
        self.0.iter_mut().for_each(|pin| pin.seen = None);
    }
}
