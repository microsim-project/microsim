//! The reads that the AT27C1024 and M27C322 share: a word-wide EPROM of 16
//! bits with a chip enable and an output enable.
//!
//! Each chip's module says what its datasheet gives. This is what they
//! have in common:
//!
//! - While CE and OE are low, the outputs show the word at the address. While
//!   either is high, they are at high impedance.
//! - The datasheets give only the longest times of a read, so the model is as
//!   slow as they allow, and shows what it does not know as levels nobody
//!   knows. When the address changes while the outputs show a word, they hold
//!   it for tOH and are then at levels nobody knows. They show the new word
//!   once tACC has passed since the address last changed, tCE since CE fell and
//!   tOE since OE fell.
//! - When CE or OE falls and turns the outputs on, they leave high impedance at
//!   once, at levels nobody knows until the word is valid.
//! - When CE or OE rises, the outputs are at levels nobody knows until tDF has
//!   passed, and float from then. On hardware they float somewhere in that
//!   time. A chip whose tOH holds the word after CE or OE as well holds it for
//!   tOH first.
//! - While CE or OE floats or is at a level nobody knows, and the other does
//!   not turn the outputs off, they are driven to levels nobody knows. While an
//!   address input floats or is at a level nobody knows, so is the word that
//!   the outputs show.

use std::sync::Arc;

use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::task::Wait;
use microsim_core::sim::{Builder, TaskCx, Time, first};

use crate::bits::drive;
use crate::output::{Loaded, Output, Voltages};

/// The outputs, which both datasheets give the same: the AT27C1024's table 5-3
/// and the M27C322's table 7. They give no maximum current.
pub(super) const OUTPUT: Output =
    Output::new(&[Voltages::new(4_500, Loaded::limit(400, 2_100), Loaded::limit(2_400, 400))]);

/// The nets of the chip's pins, bit 0 the least significant.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pins<const A: usize> {
    pub address: [NetId; A],
    pub data: [NetId; 16],
    /// CE, active low.
    pub ce: NetId,
    /// OE, active low.
    pub oe: NetId,
}

/// The times of a read.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timing {
    /// tACC, address to output, at most.
    pub address_to_output: Time,
    /// tCE, CE to output, at most.
    pub ce_to_output: Time,
    /// tOE, OE to output, at most.
    pub oe_to_output: Time,
    /// tDF, CE or OE high to output float, at most.
    pub output_float: Time,
    /// tOH, how long the outputs hold the word after the address changes,
    /// at least.
    pub output_hold: Time,
    /// Whether tOH holds the word after CE or OE rises too.
    pub hold_after_disable: bool,
}

/// The words that `contents` are, the low byte of each first.
pub(crate) fn words(contents: &[u8]) -> Vec<u16> {
    contents.as_chunks().0.iter().map(|&bytes| u16::from_le_bytes(bytes)).collect()
}

/// What the outputs do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Outputs {
    /// CE or OE is high.
    Off,
    /// CE and OE are low.
    On,
    /// CE or OE is not a plain 0 or 1, and the other is not high.
    Unclear,
}

fn outputs(ce: Level, oe: Level) -> Outputs {
    match (ce, oe) {
        (Level::High, _) | (_, Level::High) => Outputs::Off,
        (Level::Low, Level::Low) => Outputs::On,
        _ => Outputs::Unclear,
    }
}

/// Put the chip on the board, holding `words`, with its data outputs named
/// `names` in contention findings.
///
/// # Panics
///
/// If `words` does not have a word for each address.
pub(crate) fn add<const A: usize>(
    sim: &mut Builder,
    pins: Pins<A>,
    names: [&'static str; 16],
    timing: Timing,
    words: Vec<u16>,
) {
    let through = OUTPUT.of(sim);
    assert_eq!(words.len(), 1 << A, "a word for each address");
    let chip = Eprom {
        address: pins.address.map(|net| In::new(sim, net)),
        ce: In::new(sim, pins.ce),
        oe: In::new(sim, pins.oe),
        data: (0..16)
            .map(|bit| {
                Out::delayed(sim, pins.data[bit], Time::ZERO, &through).push_pull(sim, names[bit])
            })
            .collect(),
        timing,
        words: words.into(),
    };
    sim.spawn_powered(move |cx| chip.clone().run(cx));
}

/// The chip on the board: its pins and its words.
#[derive(Clone)]
struct Eprom<const A: usize> {
    address: [In; A],
    ce: In,
    oe: In,
    data: Vec<Out>,
    timing: Timing,
    words: Arc<[u16]>,
}

impl<const A: usize> Eprom<A> {
    /// Show the words, from when the power comes.
    async fn run(self, cx: TaskCx) {
        let Eprom { address, ce, oe, mut data, timing, words } = self;
        let powered_at = cx.now();
        // What the outputs are to show next, and when.
        let mut pending: Option<(Time, [Drive; 16])> = None;
        let mut shown = Outputs::Off;
        let levels = || (address.map(In::level), ce.level(), oe.level());
        let mut before = None;
        loop {
            if before.is_some() {
                let mut waits: Vec<Wait> =
                    address.iter().chain([&ce, &oe]).map(|input| input.changed()).collect();
                if let Some((due, _)) = pending {
                    waits.push(cx.until(due));
                }
                first(waits).await;
            }
            let at = cx.now();
            if let Some((_, drives)) = pending.filter(|&(due, _)| due <= at) {
                for (output, drive) in data.iter_mut().zip(drives) {
                    output.drive_after(drive, Time::ZERO);
                }
                pending = None;
            }
            let now = levels();
            if before == Some(now) {
                continue;
            }
            before = Some(now);

            let showing = outputs(now.1, now.2);
            let set = |data: &mut Vec<Out>, drive: Drive, after: Time| {
                for output in data.iter_mut() {
                    output.drive_after(drive, after);
                }
            };
            match showing {
                Outputs::On => {
                    let hold = if shown == Outputs::On { timing.output_hold } else { Time::ZERO };
                    set(&mut data, Drive::Unknown, hold);
                    let word = address
                        .iter()
                        .enumerate()
                        .try_fold(0, |index, (bit, input)| {
                            Some(index | usize::from(input.bit()?) << bit)
                        })
                        .map(|index| words[index]);
                    let drives =
                        std::array::from_fn(|bit| drive(word.map(|word| word >> bit & 1 != 0)));
                    // The return of the power is a change of every input.
                    let since = |input: &In| input.changed_at().max(powered_at);
                    let changed = address.iter().map(since).max();
                    let valid_at = (changed.expect("an address") + timing.address_to_output)
                        .max(since(&ce) + timing.ce_to_output)
                        .max(since(&oe) + timing.oe_to_output);
                    // Something changed now, so the word is valid only later.
                    pending = Some((valid_at, drives));
                }
                Outputs::Off if shown != Outputs::Off => {
                    let hold = if shown == Outputs::On && timing.hold_after_disable {
                        timing.output_hold
                    } else {
                        Time::ZERO
                    };
                    set(&mut data, Drive::Unknown, hold);
                    pending = Some((at + timing.output_float, [Drive::HighZ; 16]));
                }
                Outputs::Off => {}
                Outputs::Unclear => {
                    set(&mut data, Drive::Unknown, Time::ZERO);
                    pending = None;
                }
            }
            shown = showing;
        }
    }
}
