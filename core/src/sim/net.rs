//! Nets: the wires of a board.
//!
//! Anything that can put a level on a wire holds a driver on that wire's
//! net. The net resolves its drivers into one level and remembers every
//! change with its timestamp, which is what waveform output is made from.
//!
//! A net resolves to a level: low, high, or one of the three that are
//! neither.
//!
//! Nets have voltages too, each between two nets: see [`Nets::voltage`].
//! A driver that drives high connects its net to the VCC net of its
//! [`Rails`], and one that drives low to their GND net, each through the
//! resistance its [`Electrical`] give. An analog output drives a voltage of its
//! own above its GND net: [`Drive::Voltage`]. A [source](SourceId)
//! holds a voltage between two nets, as a battery does. No net is 0 V by
//! itself, so two circuits that nothing connects have no voltage against
//! each other.
//!
//! A pin may be on one of its own component's rails, as when a board ties
//! it to VCC. It is at that rail then, whatever pull the component has on
//! it: the pull is only a load between the rails.
//!
//! Nothing has rails unless it is given them, as on a board. A driver
//! without them that drives is reported by [`Nets::unpowered_take`].
//!
//! Analog parts are on nets as [elements](Element), which say what they are
//! and leave it to the nets to work out what that does. A net whose voltage
//! they decide in a way that is not modelled is at an unknown level: see
//! [`Nets::element_add`].
//!
//! A clock on a net is a [`Drive`] too, rather than one for each edge:
//! [`Drive::Clock`]. A net that depends on one has a level and a voltage in
//! each half of its period, worked out once when the clock starts. Its edges
//! are worked out where somebody looks, and cost nothing where nobody does.
//! What two unrelated clocks do together is not modelled: a net that depends on
//! both is at an unknown level, and so is a supply that a clock drives.
//!
//! Two levels stand for what is not a plain 0 or 1, and they are not the
//! same. A floating net is one that nothing drives: on hardware it picks up
//! noise, and that is usually a mistake on the board. An unknown net is
//! driven, but to a level the simulation does not know, such as the output
//! of a register that has not been loaded since power-up. HDLs call these Z
//! and X.

use std::collections::VecDeque;
use std::ops::{Range, RangeBounds};
use std::sync::OnceLock;

use super::Time;
use crate::Voltage;
use crate::finding::ComponentId;
use crate::map::HashMap;

mod element;
mod group;
mod track;
mod voltage;
mod wave;

use element::Placed;
pub use element::{Crystal, Element, ElementId};
use group::Group;
use track::Track;
pub use track::{Change, Changes, Cursor};
use voltage::{Input, Potentials, Steady, Ties};
pub use voltage::{InputId, Threshold, Thresholds};
use wave::Half;
pub use wave::{Edges, Square, Wave};

/// The two nets that a driver connects its net to: VCC when it drives
/// high or pulls up, GND when it drives low or pulls down.
///
/// They are any two nets. Nothing holds a voltage between them until a
/// source does: see [`Nets::source_add`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Rails {
    pub vcc: NetId,
    pub gnd: NetId,
}

/// The electrical characteristics of a driver, as its datasheet gives them.
///
/// They are the resistances through which it connects its net to its rails, and
/// the most current it may carry. Those that depend on the supply are
/// [`Electricals`].
///
/// There is a resistance in ohms for each drive, such as from VOL and VOH at
/// their currents, and the resistance of a pull-up. Every driver has them.
/// Nothing connects a net to anything without a resistance, and where
/// several drivers connect a net to different nets, the net is at the
/// voltage of the divider they form.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Electrical {
    /// Driving low, to GND.
    pub low: f64,
    /// Driving high, to VCC, and driving a [voltage](Drive::Voltage).
    pub high: f64,
    /// Pulling down, to GND.
    pub pull_down: f64,
    /// Pulling up, to VCC.
    pub pull_up: f64,
    /// The most current in amperes that it may carry while it drives low or
    /// pulls down: its absolute maximum rating, such as a pin's DC current.
    /// More is an [`Overcurrent`]. It may be infinite.
    pub max_sink: f64,
    /// The same while it drives high or pulls up, and in either direction while
    /// it drives a [voltage](Drive::Voltage).
    pub max_source: f64,
}

impl Electrical {
    /// Characteristics for a driver whose datasheet values have not been
    /// filled in yet, or for a test bench's driver, where they do not
    /// matter: 25 Ω driving, and 30 kΩ pulling, as is usual for CMOS, and no
    /// limit on the current, as the currents through made-up resistances
    /// are made up too.
    pub const PLACEHOLDER: Electrical = Electrical {
        low: 25.0,
        high: 25.0,
        pull_down: 30_000.0,
        pull_up: 30_000.0,
        max_sink: f64::INFINITY,
        max_source: f64::INFINITY,
    };

    /// The resistance through which a driver drives `drive`, if it connects
    /// its net to anything then. For a clock it depends on the half of the
    /// period.
    pub fn resistance(self, drive: Drive) -> Option<f64> {
        match drive {
            Drive::Low => Some(self.low),
            Drive::High | Drive::Voltage(_) => Some(self.high),
            Drive::PullDown => Some(self.pull_down),
            Drive::PullUp => Some(self.pull_up),
            Drive::HighZ | Drive::Unknown | Drive::Clock(_) => None,
        }
    }

    /// What `drive`, one of [`PATHS`], goes through.
    fn through(self, drive: Drive) -> Through {
        let max_current = match drive {
            Drive::Low | Drive::PullDown => self.max_sink,
            _ => self.max_source,
        };
        let ohms = self.resistance(drive).expect("a path has a resistance");
        Through { ohms, max_current }
    }
}

/// What connects a net to a rail: a resistance, and the most current that may
/// flow through it, in amperes.
#[derive(Clone, Copy)]
struct Through {
    ohms: f64,
    max_current: f64,
}

/// The electrical characteristics of a driver by its supply, the voltage of
/// its VCC net above its GND net.
///
/// Each row applies from its supply voltage up to the next one's, as a
/// datasheet gives VOL and VOH at a few supplies. The lowest applies below its
/// own too, and where nothing says what the supply is. The driver follows its
/// supply as it changes.
///
/// ```
/// # use microsim_core::sim::net::{Electrical, Electricals};
/// // 70 Ω at 3 V, and 50 Ω at 5 V.
/// let output = Electricals::by_supply([
///     (3.0, Electrical { low: 70.0, high: 70.0, ..Electrical::PLACEHOLDER }),
///     (5.0, Electrical { low: 50.0, high: 50.0, ..Electrical::PLACEHOLDER }),
/// ]);
/// assert_eq!(output.at(4.5).low, 70.0);
/// assert_eq!(output.at(5.5).low, 50.0);
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct Electricals {
    lowest: Electrical,
    /// The others, from the lowest supply up.
    above: Vec<(f64, Electrical)>,
}

impl Electricals {
    /// Characteristics from each supply voltage on.
    ///
    /// # Panics
    ///
    /// If there are none, or their supplies do not rise.
    pub fn by_supply(rows: impl IntoIterator<Item = (f64, Electrical)>) -> Electricals {
        let mut rows = rows.into_iter();
        let (mut last, lowest) = rows.next().expect("a driver has characteristics");
        let above: Vec<(f64, Electrical)> = rows.collect();
        for &(from, _) in &above {
            assert!(from > last, "characteristics from {from} V after those from {last} V");
            last = from;
        }
        Electricals { lowest, above }
    }

    /// The characteristics at a supply of `supply` volts.
    pub fn at(&self, supply: f64) -> Electrical {
        let applies = self.above.iter().rev().find(|&&(from, _)| from <= supply + voltage::AGREE);
        applies.map_or(self.lowest, |&(_, electrical)| electrical)
    }

    fn each(&self) -> impl Iterator<Item = Electrical> {
        std::iter::once(self.lowest).chain(self.above.iter().map(|&(_, electrical)| electrical))
    }

    /// The numbers that tell how it drives `drive`, as bits.
    fn bits(&self, drive: Drive) -> Vec<u64> {
        let rows = std::iter::once((0.0, self.lowest)).chain(self.above.iter().copied());
        let bits = rows.flat_map(|(from, electrical)| {
            let Through { ohms, max_current } = electrical.through(drive);
            [from, ohms, max_current].map(f64::to_bits)
        });
        bits.collect()
    }
}

/// The same at every supply.
impl From<Electrical> for Electricals {
    fn from(electrical: Electrical) -> Electricals {
        Electricals { lowest: electrical, above: Vec::new() }
    }
}

impl From<&Electricals> for Electricals {
    fn from(electricals: &Electricals) -> Electricals {
        electricals.clone()
    }
}

/// The drives that connect a net to a rail, each through a [`Path`].
const PATHS: [Drive; 4] = [Drive::Low, Drive::High, Drive::PullDown, Drive::PullUp];

/// What drivers on `rails` go through for one drive. Those of drivers that are
/// alike for it are one path, however else they differ: a net that thousands of
/// chips may pull low has a pull-up of another resistance in each.
struct Path {
    rails: Rails,
    electricals: Electricals,
    drive: Drive,
}

/// A [`Path`], by its place among those of the nets.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct PathId(u32);

/// The rails of a driver, and its path for each of [`PATHS`].
#[derive(Clone, Copy)]
struct Connection {
    rails: Rails,
    paths: [PathId; 4],
}

/// What a driver connects its net to: a voltage above a net, through a path.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Target {
    net: NetId,
    /// How far above `net` it is: nothing, but for a driver that drives a
    /// voltage.
    above: Voltage,
    path: PathId,
}

impl Connection {
    /// What `drive` connects a net to, if it does. For a clock it depends on
    /// the half of the period.
    fn target(&self, drive: Drive) -> Option<Target> {
        let Rails { vcc, gnd } = self.rails;
        let [low, high, pull_down, pull_up] = self.paths;
        let (net, path) = match drive {
            Drive::Low => (gnd, low),
            Drive::High => (vcc, high),
            Drive::PullDown => (gnd, pull_down),
            Drive::PullUp => (vcc, pull_up),
            Drive::Voltage(above) => return Some(Target { net: gnd, above, path: high }),
            Drive::HighZ | Drive::Unknown | Drive::Clock(_) => return None,
        };
        Some(Target { net, above: Voltage::from_uv(0), path })
    }
}

/// A source: it holds a voltage between two nets, as a battery does.
///
/// See [`Nets::source_add`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SourceId(u32);

struct Source {
    positive: NetId,
    negative: NetId,
    /// How far `positive` is above `negative`.
    volts: f64,
}

/// A push-pull driver that forced its net while another driver forced it
/// too: see [`Nets::push_pull`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Contention {
    pub net: NetId,
    /// When it started: the instant it was left so.
    pub time: Time,
    /// What names the push-pull driver, such as the pin "CP".
    pub by: &'static str,
    /// The component the push-pull driver belongs to.
    pub component: ComponentId,
}

/// A driver that carried more than its maximum current: see
/// [`Electrical::max_sink`] and [`Nets::settle`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Overcurrent {
    pub net: NetId,
    /// When it started: the instant it was left so.
    pub time: Time,
    /// What names the driver, if it is a push-pull output, such as the pin
    /// "CP", or else "a driver".
    pub by: &'static str,
    /// The component the driver belongs to.
    pub component: ComponentId,
    /// The current it carried, in amperes.
    pub amps: f64,
}

/// A driver without rails that began to drive its net: see
/// [`Nets::unpowered_take`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unpowered {
    pub net: NetId,
    /// When it began to drive.
    pub time: Time,
    /// The component the driver belongs to.
    pub component: ComponentId,
}

/// A change of a net, or of what an input on it reads, from before its last
/// one: see [`Nets::disorder_take`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Disorder {
    pub net: NetId,
    /// When the change was to be.
    pub time: Time,
    /// When the last one before it was.
    pub last: Time,
}

/// What one driver contributes to a net.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Drive {
    /// Not driving: an input, or a disabled output.
    #[default]
    HighZ,
    /// Weakly pulled low.
    PullDown,
    /// Weakly pulled high.
    PullUp,
    /// Strongly driven low.
    Low,
    /// Strongly driven high.
    High,
    /// Strongly driven to a level nobody knows: 0 or 1, but which is not
    /// known.
    Unknown,
    /// Strongly driven to a voltage above the driver's GND net, as an analog
    /// output does. That is no level by itself, so its net is at
    /// [`Level::Unknown`], and each input reads it by its voltage: see
    /// [`Nets::read`].
    Voltage(Voltage),
    /// Strongly driven high and low in turn, by a clock. It is driven once, and
    /// lasts until the driver drives something else.
    Clock(Square),
}

impl Drive {
    /// Whether it drives strongly, rather than pulls.
    fn forces(self) -> bool {
        !matches!(self, Drive::HighZ | Drive::PullDown | Drive::PullUp)
    }

    /// What it is in `half` of the clock's period, if it is one.
    fn in_half(self, half: Half) -> Drive {
        match (self, half) {
            (Drive::Clock(_), Half::High) => Drive::High,
            (Drive::Clock(_), Half::Low) => Drive::Low,
            (drive, _) => drive,
        }
    }
}

/// The resolved state of a net.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Low,
    High,
    /// Nothing drives the net, or opposing pulls cancel out.
    Floating,
    /// Something drives the net, but nobody knows to which level: a driver
    /// drives [`Drive::Unknown`], or a voltage, which each input reads by its
    /// own thresholds, or the level depends on an element that is
    /// not solved (see [`Nets::element_add`]). That is no short, even with
    /// another driver driving 0 or 1, because nobody knows whether they oppose.
    Unknown,
    /// Two drivers force opposite levels: a short circuit. A simulation
    /// stops with [`Fault::ShortCircuit`](crate::Fault::ShortCircuit) when an instant ends
    /// with a net like this.
    Conflict,
}

impl Level {
    /// The level as a bit, if it is a plain 0 or 1.
    pub fn bit(self) -> Option<bool> {
        match self {
            Level::Low => Some(false),
            Level::High => Some(true),
            Level::Floating | Level::Unknown | Level::Conflict => None,
        }
    }

    /// VCD value character.
    pub fn vcd(self) -> char {
        match self {
            Level::Low => '0',
            Level::High => '1',
            Level::Floating => 'z',
            Level::Unknown | Level::Conflict => 'x',
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NetId(u32);

impl NetId {
    /// Nets are numbered from zero in the order they were added.
    pub fn index(self) -> usize {
        self.0 as usize
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DriverId(u32);

/// One of a driver's two rails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Rail {
    Vcc,
    Gnd,
}

/// Which end of a supply a net is, by what holds it: the VCC of drivers or the
/// positive end of sources, or their GND or negative end.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Side {
    #[default]
    Neither,
    Vcc,
    Gnd,
    Both,
}

impl Side {
    fn and(self, other: Side) -> Side {
        match self {
            Side::Neither => other,
            side if side == other => side,
            _ => Side::Both,
        }
    }
}

/// How the drivers whose own rail a net is see it. Few nets have any.
#[derive(Clone, Copy, Default)]
struct OwnRail {
    /// How many drivers of the net have it as their VCC, and as their GND.
    vcc: u32,
    gnd: u32,
    /// How many of them force it to their other rail, which shorts the two.
    shorted: u32,
}

/// One driver of a net.
struct Driver {
    drive: Drive,
    /// The component it belongs to.
    component: ComponentId,
    /// What it connects its net to, if it was given rails.
    connection: Option<Connection>,
    /// The rail its net is, if its net is one of its own rails.
    on_rail: Option<Rail>,
    /// What names it if it is a push-pull output: one that must be the
    /// only driver forcing the net while it forces it.
    push_pull: Option<&'static str>,
    /// Whether it carried more than its maximum current when an instant
    /// last ended.
    over: bool,
}

struct Net {
    name: String,
    drivers: Vec<Driver>,
    /// Whether any driver is push-pull: most nets have none to look for.
    has_push_pull: bool,
    /// Since when a push-pull driver forces the net while another driver
    /// forces it too, as of the last batch.
    contended: Option<Time>,
    /// Whether it was shorted, and whether contended, when an instant last
    /// ended: see [`Nets::settle`].
    settled: (bool, bool),
    /// Driven since an instant last ended: it is in [`Nets::unsettled`].
    unsettled: bool,
    /// When the last batch that drove it was, or the last change of a
    /// source.
    since: Time,
    /// How many of its drivers carried more than their maximum current when
    /// an instant last ended.
    overs: u32,
    /// How many drivers drive each [`Drive`]: a net may have thousands of
    /// drivers, and is resolved on every change of one. A clock counts as high
    /// here, and as low in `clocking`.
    counts: Counts,
    /// What there is to it with clocks, once it had to do with any. Most nets
    /// never do.
    clocking: Option<Box<Clocking>>,
    /// The drivers whose own rail it is.
    own_rail: OwnRail,
    /// Driven in the batch being applied: it is in [`Nets::touched`].
    touched: bool,
    /// A driver has started or stopped driving it in that batch while its
    /// level is that of an element that is not solved.
    redriven: bool,
    /// Someone wants to be told when this net changes.
    watched: bool,
    /// It has changed, and nobody was told yet: it is in [`Nets::changed`].
    reported: bool,
    /// What the net has carried, from time zero on.
    track: Track,
    /// How often the wave has changed from one batch of drives to the next. A
    /// batch is what one round of the simulation asks for: changes that cancel
    /// out within it, such as one driver letting go while another takes over,
    /// are not counted. Changes that cancel out over several rounds of one
    /// instant are, although they leave no trace in the history.
    ///
    /// A change of what an input on the net reads counts too, as it may come
    /// without one of the level, when a supply changes. So does a driver that
    /// starts or stops on a net whose level is not solved, such as a crystal's,
    /// which does not show it.
    waves: u64,
    /// The same, with the edges of its clocks that are over: see
    /// [`Nets::changes`].
    changes: u64,
    /// How many drivers have the net as a rail, and how many sources are
    /// on it. While none are, the net is a leaf: see [`Nets::set`].
    joined: u32,
    /// Which end of a supply those have it as.
    side: Side,
    /// The inputs that read the net, or compare another net against it, by
    /// index.
    inputs: Vec<u32>,
    /// How far its voltage can move until one of them reads anything else, if
    /// that was worked out since one last read again.
    steady: Option<Steady>,
    /// The nets its drivers connect it to, with a clock counted as high.
    tied: Ties,
    /// The elements on it, each once.
    elements: Vec<ElementId>,
    /// How many of them would decide its voltage in a way that is not
    /// modelled, while it is a leaf: see [`Net::is_unsolved`].
    unsolved: u32,
    /// How many resistors on it are part of a network: see [`Group`].
    resistors: u32,
    /// The group it is in, by index, if it is a leaf with any of those.
    group: Option<u32>,
    /// Whether the voltage of that group is not solved.
    unsolved_group: bool,
}

/// What clocks do to a net.
#[derive(Default)]
struct Clocking {
    /// The clock of each of its drivers that drives one.
    drivers: Vec<Square>,
    /// What drives it in the low half of a clock's period, while a driver of
    /// its own drives one. The net itself keeps what does in the high half.
    counts: Counts,
    tied: Ties,
    /// The clock that decides its voltage, which may be on another net of its
    /// group, if just one does and the net is not held.
    clock: Option<Square>,
    /// Whether clocks decide it in a way that is not modelled: several, or one
    /// on a net that is held.
    mixed: bool,
    /// How many of its track and those of the inputs that read it run with a
    /// clock now.
    ticking: u32,
}

impl Driver {
    /// What it does to the level and the voltage of its net while it drives
    /// `drive`. On one of its own rails, a pull does nothing: the net is that
    /// rail.
    fn effect(&self, drive: Drive) -> Drive {
        match drive {
            Drive::PullDown | Drive::PullUp if self.on_rail.is_some() => Drive::HighZ,
            drive => drive,
        }
    }

    /// Whether driving `drive` connects its two rails, as its net is one and
    /// it forces the net to the other.
    fn shorts(&self, drive: Drive) -> bool {
        match (self.on_rail, drive) {
            (Some(Rail::Gnd), Drive::Voltage(volts)) => volts != Voltage::from_uv(0),
            (Some(Rail::Vcc), Drive::Low | Drive::Voltage(_))
            | (Some(Rail::Gnd), Drive::High)
            | (Some(_), Drive::Clock(_)) => true,
            _ => false,
        }
    }

    /// The current in amperes that it carries in `half` of a clock's period, as
    /// `potentials` place its net `net`, if it is more than it may carry.
    fn overcurrent(&self, net: NetId, half: Half, potentials: &Potentials) -> Option<f64> {
        let target = self.connection?.target(self.drive.in_half(half))?;
        potentials.overcurrent(net, half, target)
    }
}

impl Net {
    /// How many of its drivers drive each way in `half` of a clock's period,
    /// and what they connect it to.
    fn drives(&self, half: Half) -> (&Counts, &Ties) {
        match (&self.clocking, half) {
            (Some(low), Half::Low) if !low.drivers.is_empty() => (&low.counts, &low.tied),
            _ => (&self.counts, &self.tied),
        }
    }

    /// See [`Clocking::clock`].
    fn clock(&self) -> Option<Square> {
        self.clocking.as_ref()?.clock
    }

    /// See [`Clocking::mixed`].
    fn is_mixed(&self) -> bool {
        self.clocking.as_ref().is_some_and(|clocking| clocking.mixed)
    }

    /// The clocks that its own drivers drive.
    fn clocks(&self) -> &[Square] {
        self.clocking.as_ref().map_or(&[], |clocking| &clocking.drivers)
    }

    /// The halves of a clock's period to look at it in: one, unless a clock
    /// decides its voltage.
    fn halves(&self) -> &'static [Half] {
        if self.clock().is_some() { &[Half::High, Half::Low] } else { &[Half::High] }
    }

    /// Count its driver with `connection`, which had the effect `was`, as
    /// having the effect `is`.
    fn recount(&mut self, was: Drive, is: Drive, connection: Option<Connection>) {
        if let Drive::Clock(clock) = is {
            let low = self.clocking.get_or_insert_default();
            if low.drivers.is_empty() {
                (low.counts, low.tied) = (self.counts, self.tied.clone());
            }
            low.drivers.push(clock);
        }
        let count = |counts: &mut Counts, tied: &mut Ties, half| {
            let (was, is) = (was.in_half(half), is.in_half(half));
            counts.remove(was);
            counts.add(is);
            if let Some(connection) = connection {
                tied.count(was, connection, true);
                tied.count(is, connection, false);
            }
        };
        count(&mut self.counts, &mut self.tied, Half::High);
        if let Some(low) = self.clocking.as_mut().filter(|low| !low.drivers.is_empty()) {
            count(&mut low.counts, &mut low.tied, Half::Low);
            if let Drive::Clock(clock) = was {
                let index = low.drivers.iter().position(|&other| other == clock);
                low.drivers.swap_remove(index.expect("a clock is counted before it stops"));
            }
        }
    }

    /// Whether any of its drivers drives or pulls it.
    fn is_driven(&self) -> bool {
        self.counts.0[Counts::index(Drive::PullDown)..].iter().any(|&count| count > 0)
    }

    /// The level that its drivers give it in `half` of a clock's period, by
    /// themselves. Different clocks that force it oppose each other sooner or
    /// later.
    fn driven(&self, half: Half) -> Level {
        let clocks = self.clocks();
        if clocks.iter().any(|&clock| clock != clocks[0]) {
            return Level::Conflict;
        }
        resolve(self.drives(half).0)
    }

    /// What it carries, without what resistors connect it to.
    fn wave(&self) -> Wave {
        Wave::of(self.clock(), |half| self.resolve(half))
    }

    /// Whether its drivers force it to several nets, and so may join domains.
    /// A clock joins none, as what it forces the net to changes all the time.
    fn joins(&self) -> bool {
        self.clocks().is_empty() && self.tied.forces_several()
    }

    /// The level that its drivers give it in `half` of a clock's period,
    /// without what resistors connect it to: see [`Group`]. Where they give
    /// none, it is at the rail that it is to those of its drivers whose own
    /// rail it is, if they agree.
    fn resolve(&self, half: Half) -> Level {
        if self.own_rail.shorted > 0 {
            return Level::Conflict;
        }
        match (self.driven(half), self.own_rail) {
            (Level::Conflict, _) => Level::Conflict,
            _ if self.is_unsolved() => Level::Unknown,
            (Level::Floating, OwnRail { vcc: 1.., gnd: 0, .. }) => Level::High,
            (Level::Floating, OwnRail { vcc: 0, gnd: 1.., .. }) => Level::Low,
            (level, _) => level,
        }
    }

    /// Whether its voltage depends on elements that are not solved, or on
    /// clocks in a way that is not modelled.
    ///
    /// Only a leaf's depends on elements. Any other net is taken to be held by
    /// its sources and drivers whatever is on it, as a supply is.
    fn is_unsolved(&self) -> bool {
        self.is_mixed() || (self.unsolved > 0 || self.unsolved_group) && self.joined == 0
    }

    /// Whether currents flow through its drivers that are worked out.
    fn is_loaded(&self) -> bool {
        let loads = || self.halves().iter().any(|&half| self.drives(half).1.loads());
        self.joined == 0 && (self.group.is_some() || loads())
    }

    /// Whether it carries a clock now, or an input on it reads one.
    #[inline]
    fn ticks(&self) -> bool {
        self.clocking.as_ref().is_some_and(|clocking| clocking.ticking > 0)
    }

    /// Count that a wave on it, its own or an input's, was `before` and is
    /// `after` now.
    fn count_ticking(&mut self, before: Wave, after: Wave) {
        let [ran, runs] = [before, after].map(|wave| wave.clock().is_some());
        if ran || runs {
            let clocking = self.clocking.get_or_insert_default();
            clocking.ticking += u32::from(runs);
            clocking.ticking -= u32::from(ran);
        }
    }

    /// Have its last wave be `wave`, since when it began, as something was
    /// added at `now` that was there all along.
    fn put_right(&mut self, wave: Wave, now: Time) {
        let (since, before) = self.track.last();
        self.count_ticking(before, wave);
        self.track.put_right(wave);
        // The edges of a clock that goes on are still counted as its own.
        let [over, running] = [before, wave].map(|wave| wave.edges_between(since, now));
        self.changes += over.saturating_sub(running);
    }

    /// The push-pull driver that forces the net while another driver forces
    /// it too, if one does.
    fn contender(&self) -> Option<(&'static str, ComponentId)> {
        let forcing: u32 = self.counts.0[Counts::index(Drive::Low)..].iter().sum();
        if forcing < 2 || !self.has_push_pull {
            return None;
        }
        self.drivers.iter().find_map(|driver| {
            driver.push_pull.filter(|_| driver.drive.forces()).map(|by| (by, driver.component))
        })
    }
}

/// How many drivers drive each [`Drive`] in one half of a clock's period, by
/// its index.
#[derive(Clone, Copy, Default)]
struct Counts([u32; 7]);

impl Counts {
    /// Those that force the net come last, from [`Drive::Low`] on.
    fn index(drive: Drive) -> usize {
        match drive {
            Drive::HighZ => 0,
            Drive::PullDown => 1,
            Drive::PullUp => 2,
            Drive::Low => 3,
            Drive::High => 4,
            Drive::Unknown => 5,
            Drive::Voltage(_) => 6,
            Drive::Clock(_) => unreachable!("a clock is high or low in each half"),
        }
    }

    fn add(&mut self, drive: Drive) {
        self.0[Counts::index(drive)] += 1;
    }

    fn remove(&mut self, drive: Drive) {
        self.0[Counts::index(drive)] -= 1;
    }

    fn has(&self, drive: Drive) -> bool {
        self.0[Counts::index(drive)] > 0
    }

    /// Whether any driver drives a voltage, whichever it is.
    fn has_voltage(&self) -> bool {
        self.has(Drive::Voltage(Voltage::from_uv(0)))
    }
}

/// When a level or a voltage is asked for.
#[derive(Clone, Copy)]
enum When {
    /// At a time that no wave has changed since.
    At(Time),
    /// In one half of the period of the clock that decides it, if one does.
    In(Half),
}

fn resolve(counts: &Counts) -> Level {
    let has = |wanted| counts.has(wanted);
    match (has(Drive::Low), has(Drive::High)) {
        (true, true) => Level::Conflict,
        // Which way a voltage reads depends on the reader's thresholds, as with
        // pulls that oppose each other below.
        _ if has(Drive::Unknown) || counts.has_voltage() => Level::Unknown,
        (true, false) => Level::Low,
        (false, true) => Level::High,
        (false, false) => match (has(Drive::PullDown), has(Drive::PullUp)) {
            (true, false) => Level::Low,
            (false, true) => Level::High,
            // Which way a divider reads depends on its resistances and
            // the reader's thresholds: see `Nets::read`.
            (true, true) => Level::Unknown,
            (false, false) => Level::Floating,
        },
    }
}

/// All nets of one simulation.
#[derive(Default)]
pub struct Nets {
    /// The time that the nets are looked at, which matters to those that carry
    /// clocks.
    now: Time,
    /// How many drivers drive a clock. Most boards have none.
    clocks: u32,
    nets: Vec<Net>,
    sources: Vec<Source>,
    /// What the drivers connect their nets through, by id, and the id of each,
    /// by its rails and [`Electricals::bits`].
    paths: Vec<Path>,
    path_ids: HashMap<(Rails, Vec<u64>), PathId>,
    /// The voltages that the sources and drivers give, worked out when
    /// first asked for after one of them changed.
    potentials: OnceLock<Potentials>,
    /// For each driver: its net, and its index among that net's drivers.
    drivers: Vec<(NetId, usize)>,
    /// Watched nets that changed and have not been collected yet.
    changed: VecDeque<NetId>,
    /// Nets driven since the last commit, with their wave before, since when
    /// they had it, and the time of the batch.
    touched: Vec<(NetId, (Time, Wave), Time)>,
    /// Nets driven since an instant last ended.
    unsettled: Vec<NetId>,
    /// Nets that an instant ended shorted, and since when, not collected
    /// yet.
    shorts: VecDeque<(NetId, Time)>,
    /// Nets that an instant ended contended, since when, and the push-pull
    /// driver that found it so, not collected yet.
    contentions: VecDeque<Contention>,
    /// Drivers without rails that began to drive, not collected yet.
    unpowered: VecDeque<Unpowered>,
    /// Drivers that an instant ended carrying more than their maximum
    /// current, not collected yet.
    overcurrents: VecDeque<Overcurrent>,
    /// The first change that came out of the order of time, not collected yet.
    disorder: Option<Disorder>,
    /// When the first change since an instant last ended was that may have
    /// changed the currents on every net: one of a source, or a drive of a
    /// net that is not a leaf.
    recheck: Option<Time>,
    /// The rails of each component that was given any, by its id.
    rails: Vec<Option<Rails>>,
    /// The comparators that say whether each component has power, if it was
    /// given any, by its id.
    power: Vec<Vec<InputId>>,
    /// The inputs that [`Nets::input_add`] and [`Nets::crossing_add`]
    /// registered, by id.
    inputs: Vec<Input>,
    /// The elements on the nets, by id.
    elements: Vec<Placed>,
    /// The groups that resistors join leaves into. One that is no longer needed
    /// is empty.
    groups: Vec<Group>,
    /// The inputs that must read again after the batch being applied.
    reread: Reread,
}

/// Which inputs must read again.
#[derive(Default)]
enum Reread {
    #[default]
    None,
    /// Those on these nets.
    On(Vec<NetId>),
    All,
}

impl Reread {
    /// Have those on `nets` read again too.
    fn add(&mut self, nets: &[NetId]) {
        match self {
            Reread::None => *self = Reread::On(nets.to_vec()),
            Reread::On(others) => others.extend(nets),
            Reread::All => {}
        }
    }
}

impl Nets {
    pub fn new() -> Self {
        Self::default()
    }

    /// Add a source that holds `positive` at `volts` above `negative`.
    pub fn source_add(
        &mut self,
        positive: NetId,
        negative: NetId,
        volts: impl Into<Voltage>,
    ) -> SourceId {
        let volts = volts.into().as_volts();
        self.sources.push(Source { positive, negative, volts });
        self.hold(positive, Side::Vcc);
        self.hold(negative, Side::Gnd);
        self.invalidate();
        SourceId(self.sources.len() as u32 - 1)
    }

    /// The first source that was added to hold `positive` above `negative`.
    pub fn source_between(&self, positive: NetId, negative: NetId) -> Option<SourceId> {
        let of = |source: &Source| (source.positive, source.negative) == (positive, negative);
        self.sources.iter().position(of).map(|index| SourceId(index as u32))
    }

    /// Change the voltage that a source holds, from `time` on.
    pub fn source_set(&mut self, source: SourceId, volts: impl Into<Voltage>, time: Time) {
        self.advance(time);
        self.sources[source.0 as usize].volts = volts.into().as_volts();
        self.invalidate();
        self.recheck.get_or_insert(time);
        self.reread(time);
    }

    /// The voltage of `net` above `against` now, in volts, if there is one
    /// that is known.
    ///
    /// There is none between two nets that no chain of sources and drivers
    /// connects. A net that nothing drives is connected to nothing, and
    /// neither is one with a driver driving [`Drive::Unknown`]. A driver
    /// without rails connects its net to nothing. There is none either among
    /// nets whose sources and drivers disagree, such as a net driven high and
    /// low from rails that a source holds apart: a short.
    pub fn voltage(&self, net: NetId, against: NetId) -> Option<f64> {
        let potentials = self.potentials.get_or_init(|| Potentials::of(self));
        potentials.between(net, against, When::At(self.now))
    }

    /// Add a net. It floats until something drives it.
    pub fn add(&mut self, name: impl Into<String>) -> NetId {
        let id = NetId(self.nets.len() as u32);
        self.nets.push(Net {
            name: name.into(),
            drivers: Vec::new(),
            has_push_pull: false,
            contended: None,
            settled: (false, false),
            unsettled: false,
            since: Time::ZERO,
            overs: 0,
            counts: Counts::default(),
            clocking: None,
            own_rail: OwnRail::default(),
            touched: false,
            redriven: false,
            watched: false,
            reported: false,
            track: Track::new(Time::ZERO, Wave::Steady(Level::Floating)),
            waves: 0,
            changes: 0,
            joined: 0,
            side: Side::default(),
            inputs: Vec::new(),
            steady: None,
            tied: Ties::default(),
            elements: Vec::new(),
            unsolved: 0,
            resistors: 0,
            group: None,
            unsolved_group: false,
        });
        if let Some(potentials) = self.potentials.get_mut() {
            potentials.push();
        }
        id
    }

    /// The rails of the drivers that `component` adds, if
    /// [`Nets::rails_set`] gave it any.
    pub fn rails(&self, component: ComponentId) -> Option<Rails> {
        self.rails.get(component.0 as usize).copied().flatten()
    }

    /// Put `component` on `rails`: the drivers it adds from now on connect
    /// their nets to those two.
    pub fn rails_set(&mut self, component: ComponentId, rails: Rails) {
        let index = component.0 as usize;
        if self.rails.len() <= index {
            self.rails.resize(index + 1, None);
        }
        self.rails[index] = Some(rails);
    }

    /// Have `component` be powered from `time` on unless each of `supplies` is
    /// known to have no voltage above `gnd`. A component that this is not
    /// called for always is.
    pub(crate) fn power_from(
        &mut self,
        component: ComponentId,
        supplies: &[NetId],
        gnd: NetId,
        time: Time,
    ) {
        let on = supplies.iter().map(|&supply| self.supply_crossing_add(supply, gnd, time));
        let on = on.collect();
        let index = component.0 as usize;
        if self.power.len() <= index {
            self.power.resize(index + 1, Vec::new());
        }
        self.power[index] = on;
    }

    /// Register a comparator that reads low while `supply` has no voltage above
    /// `gnd`.
    pub(crate) fn supply_crossing_add(&mut self, supply: NetId, gnd: NetId, time: Time) -> InputId {
        // The smallest voltage that is one.
        let on = Voltage::from_uv(1);
        self.crossing_add(supply, gnd, on, time)
    }

    /// The nets that `component` has its power from, which are none if nothing
    /// checks that it has any.
    pub(super) fn power_nets(&self, component: ComponentId) -> impl Iterator<Item = NetId> {
        self.power_inputs(component).iter().map(|&on| self.input_net(on))
    }

    fn power_inputs(&self, component: ComponentId) -> &[InputId] {
        self.power.get(component.0 as usize).map_or(&[], |on| on)
    }

    /// Whether `component` has power now, as far as anything checks it: see
    /// [`Builder::power_from`](super::Builder::power_from).
    pub fn is_powered(&self, component: ComponentId) -> bool {
        let inputs = self.power_inputs(component);
        inputs.is_empty() || inputs.iter().any(|&on| self.reading(on) != Level::Low)
    }

    /// Since when `component` has had power, or been without, if anything
    /// checks it. With several supplies, since the last change of any.
    pub(crate) fn power_since(&self, component: ComponentId) -> Option<Time> {
        let inputs = self.power_inputs(component).iter();
        inputs.map(|&on| self.reading_stretch_at(on, self.now).0).max()
    }

    /// The drivers of `component` that drive their nets now, and what they
    /// drive.
    pub(crate) fn drives_of(
        &self,
        component: ComponentId,
    ) -> impl Iterator<Item = (DriverId, Drive)> {
        let drives = self.drivers.iter().enumerate().map(|(id, &(net, index))| {
            let driver = &self.nets[net.0 as usize].drivers[index];
            (DriverId(id as u32), driver)
        });
        drives
            .filter(move |(_, driver)| driver.component == component)
            .map(|(id, driver)| (id, driver.drive))
            .filter(|&(_, drive)| drive != Drive::HighZ)
    }

    /// When what the net of `driver` carries last changed.
    pub(crate) fn last_change_of(&self, driver: DriverId) -> Time {
        let (net, _) = self.drivers[driver.0 as usize];
        self.nets[net.index()].track.last().0
    }

    /// Attach a new driver to a net, for `component`, on the component's
    /// rails, with `electricals`. It starts out not driving.
    ///
    /// The driver of a component without rails is reported by
    /// [`Nets::unpowered_take`] when it drives.
    ///
    /// # Panics
    ///
    /// If a resistance is not a positive number of ohms.
    pub fn driver_add(
        &mut self,
        net: NetId,
        component: ComponentId,
        electricals: impl Into<Electricals>,
    ) -> DriverId {
        self.attach(net, component, self.rails(component), &electricals.into())
    }

    /// Attach a new driver to a net, for `component`, that connects the net
    /// to the nets of `rails` with `electricals`. It starts out not
    /// driving. `net` may be one of `rails`: it is at that rail then.
    ///
    /// # Panics
    ///
    /// If a resistance is not a positive number of ohms.
    pub fn driver_add_on(
        &mut self,
        net: NetId,
        component: ComponentId,
        rails: Rails,
        electricals: impl Into<Electricals>,
    ) -> DriverId {
        self.attach(net, component, Some(rails), &electricals.into())
    }

    /// Work every voltage out again when next asked for, and have every input
    /// read again, after something was added or a source changed.
    ///
    /// The inputs read when [`Nets::reread`] is next called, which
    /// [`Nets::advance`] does before time moves on. Doing so each time would
    /// have a board take a time to build that grows with the square of its
    /// size.
    fn invalidate(&mut self) {
        self.potentials.take();
        self.reread = Reread::All;
    }

    /// Count one more source or driver that has `net` as a rail, as its `side`,
    /// so that it is no leaf.
    fn hold(&mut self, net: NetId, side: Side) {
        let state = &mut self.nets[net.0 as usize];
        let was_unsolved = state.is_unsolved();
        let before = state.side;
        // A leaf is where the divider of its drivers puts it, and a held net
        // where they force it, as if through no resistance.
        let moves = state.joined == 0 && state.is_driven();
        state.joined += 1;
        state.side = state.side.and(side);
        // The first hold changes the side too, as a leaf is on neither.
        let regroup = state.resistors > 0 && before != state.side;
        let clocked = !state.clocks().is_empty();
        if clocked {
            self.reclock(net);
        }
        if was_unsolved || clocked {
            // Its elements never decided its voltage: its last level is put
            // right, rather than changed.
            self.put_right(net, self.nets[net.index()].wave());
        }
        if was_unsolved || clocked || moves {
            self.invalidate();
        }
        if regroup {
            self.regroup(&[net], None);
        }
    }

    fn attach(
        &mut self,
        net: NetId,
        component: ComponentId,
        rails: Option<Rails>,
        electricals: &Electricals,
    ) -> DriverId {
        for electrical in electricals.each() {
            let Electrical { low, high, pull_down, pull_up, max_sink, max_source } = electrical;
            assert!(
                [low, high, pull_down, pull_up].iter().all(|&ohms| ohms > 0.0 && ohms.is_finite()),
                "a driver's resistances are positive numbers of ohms: {electrical:?}"
            );
            assert!(
                max_sink > 0.0 && max_source > 0.0,
                "a driver's maximum current is a positive number of amperes: {electrical:?}"
            );
        }
        if let Some(Rails { vcc, gnd }) = rails {
            self.hold(vcc, Side::Vcc);
            self.hold(gnd, Side::Gnd);
        }
        let on_rail = rails.and_then(|rails| match net {
            net if net == rails.vcc => Some(Rail::Vcc),
            net if net == rails.gnd => Some(Rail::Gnd),
            _ => None,
        });
        let connection = rails.map(|rails| self.connect(rails, electricals));
        let state = &mut self.nets[net.0 as usize];
        let driver = Driver {
            drive: Drive::HighZ,
            component,
            connection,
            on_rail,
            push_pull: None,
            over: false,
        };
        state.drivers.push(driver);
        state.counts.add(Drive::HighZ);
        if let Some(low) = &mut state.clocking {
            low.counts.add(Drive::HighZ);
        }
        if let Some(rail) = on_rail {
            match rail {
                Rail::Vcc => state.own_rail.vcc += 1,
                Rail::Gnd => state.own_rail.gnd += 1,
            }
            // The net was the rail all along: its last level is put right,
            // rather than changed.
            let wave = state.wave();
            self.put_right(net, wave);
            self.reread = Reread::All;
        }
        self.drivers.push((net, self.nets[net.index()].drivers.len() - 1));
        DriverId(self.drivers.len() as u32 - 1)
    }

    /// The paths of a driver on `rails` with `electricals`: those of the
    /// drivers alike.
    fn connect(&mut self, rails: Rails, electricals: &Electricals) -> Connection {
        let paths = PATHS.map(|drive| {
            let new = PathId(self.paths.len() as u32);
            let id = *self.path_ids.entry((rails, electricals.bits(drive))).or_insert(new);
            if id == new {
                let path = Path { rails, electricals: electricals.clone(), drive };
                if let Some(potentials) = self.potentials.get_mut() {
                    potentials.path_push(&path);
                }
                self.paths.push(path);
            }
            id
        });
        Connection { rails, paths }
    }

    /// Mark a driver as a push-pull output, named by `by`: while it forces its
    /// net, low, high or to a level nobody knows, no other driver may force
    /// the net too. When an instant ends with it so, [`Nets::contention_take`]
    /// reports it.
    ///
    /// Open-drain outputs and pulls are not push-pull: several may drive a
    /// net low together, as on an I²C bus.
    pub fn push_pull(&mut self, driver: DriverId, by: &'static str) {
        let (net, index) = self.drivers[driver.0 as usize];
        let net = &mut self.nets[net.0 as usize];
        net.drivers[index].push_pull = Some(by);
        net.has_push_pull = true;
    }

    /// Change what a driver contributes, at the given time: a batch of one.
    ///
    /// Times must not go backwards on any one net: see
    /// [`Nets::disorder_take`].
    pub fn drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        self.drive_together([(driver, drive, time)]);
    }

    /// Change several drivers as one batch: what one round of the
    /// simulation asks for. Only where a net ends up counts as a change, not
    /// the levels it passes through as the changes are applied one by one,
    /// so the order of changes at one instant does not matter.
    ///
    /// Changes at different times are batches of their own, so they must
    /// come in time order. Times must not go backwards on any one net.
    pub fn drive_together(&mut self, changes: impl IntoIterator<Item = (DriverId, Drive, Time)>) {
        let mut batch_time = None;
        for (driver, drive, time) in changes {
            if let Some(batch_time) = batch_time.filter(|&batch_time| batch_time != time) {
                self.commit();
                self.reread(batch_time);
            }
            batch_time = Some(time);
            self.advance(time);
            self.set(driver, drive, time);
        }
        self.commit();
        if let Some(time) = batch_time {
            self.reread(time);
        }
    }

    /// Look at the nets as they are at `time` from now on, if it is later than
    /// what they were looked at before.
    pub(crate) fn advance(&mut self, time: Time) {
        if time > self.now {
            self.catch_up();
            self.now = time;
        }
    }

    /// Have the inputs read now what was added since they last did.
    pub(super) fn catch_up(&mut self) {
        // In the middle of a batch they read at its end.
        if self.touched.is_empty() {
            self.reread(self.now);
        }
    }

    /// Count and report the nets whose wave differs from before the batch.
    fn commit(&mut self) {
        let mut touched = std::mem::take(&mut self.touched);
        for (net_id, before, batch) in touched.drain(..) {
            let net = &mut self.nets[net_id.0 as usize];
            net.touched = false;
            let redriven = std::mem::take(&mut net.redriven);
            net.since = batch;
            net.contended = net.contender().map(|_| net.contended.unwrap_or(batch));
            if !std::mem::replace(&mut net.unsettled, true) {
                self.unsettled.push(net_id);
            }
            let (_, wave) = net.track.last();
            if wave != before.1 {
                self.count_change(net_id, before, wave);
                self.report(net_id);
            } else if redriven {
                self.nets[net_id.index()].waves += 1;
                self.report(net_id);
            }
        }
        self.touched = touched;
    }

    /// Count `net` among those that the batch being applied at `time` may
    /// change, with its wave before. Whether it can change then, as it has not
    /// changed later.
    fn touch(&mut self, net: NetId, time: Time) -> bool {
        let state = &mut self.nets[net.index()];
        let last @ (last_time, _) = state.track.last();
        if time < last_time {
            self.disorder.get_or_insert(Disorder { net, time, last: last_time });
            return false;
        }
        if !std::mem::replace(&mut state.touched, true) {
            self.touched.push((net, last, time));
        }
        true
    }

    /// Have `net` carry `wave` from `time` on, outside a batch.
    fn wave_change(&mut self, net: NetId, wave: Wave, time: Time) {
        self.advance(time);
        let state = &mut self.nets[net.index()];
        let before @ (last, carried) = state.track.last();
        if wave == carried {
            return;
        }
        if time < last {
            self.disorder.get_or_insert(Disorder { net, time, last });
            return;
        }
        state.track.note(wave, time);
        self.count_change(net, before, wave);
        self.report(net);
    }

    /// Count that a wave on `net`, its own or an input's, was `before.1` since
    /// `before.0` until now, and is `after` from there on.
    fn count_change(&mut self, net: NetId, before: (Time, Wave), after: Wave) {
        let state = &mut self.nets[net.index()];
        state.waves += 1;
        state.changes += 1 + before.1.edges_between(before.0, self.now);
        state.count_ticking(before.1, after);
    }

    /// Have the last wave of `net` be `wave`: see [`Net::put_right`].
    fn put_right(&mut self, net: NetId, wave: Wave) {
        self.nets[net.index()].put_right(wave, self.now);
    }

    /// Have [`Nets::change_take`] report `net`, if anyone wants to be told.
    fn report(&mut self, net: NetId) {
        // One edge changes the net, and then what each input on it reads.
        let state = &mut self.nets[net.index()];
        if state.watched && !std::mem::replace(&mut state.reported, true) {
            self.changed.push_back(net);
        }
    }

    /// Work out again which clock decides the voltage of `net` and of those
    /// that resistors connect to it, after one on them started or stopped, or
    /// they were connected.
    fn reclock(&mut self, net: NetId) {
        let group = self.nets[net.index()].group;
        let group = group.map(|group| self.groups[group as usize].nets.clone());
        let nets = group.unwrap_or_else(|| vec![net]);
        let states = || nets.iter().map(|net| &self.nets[net.index()]);
        let mut clocks = states().flat_map(Net::clocks);
        let clock = clocks.next().copied();
        let mixed = clock.is_some_and(|clock| {
            clocks.any(|&other| other != clock) || states().any(|net| net.joined > 0)
        });
        for net in nets {
            let state = &mut self.nets[net.index()];
            if clock.is_some() || state.clocking.is_some() {
                let clocking = state.clocking.get_or_insert_default();
                (clocking.clock, clocking.mixed) = (clock.filter(|_| !mixed), mixed);
            }
        }
    }

    /// Change a driver and the history, without counting the change yet.
    ///
    /// A change on a leaf net, which no driver has as a rail and no source
    /// is on, changes the voltage of that net only, unless its drivers
    /// force it to several nets before or after, which may join domains:
    /// see [`Potentials::place`]. The voltages of the others stay, and only
    /// its own inputs read again, unless it moves too little for any of them:
    /// see [`Steady`]. With one that resistors connect to others, that goes
    /// for its [`Group`], whose inputs always read again. A change on any other
    /// net may join or part nets, and everything is worked out again.
    ///
    /// This keeps a change of a pin's level from costing as much as the
    /// whole board. Working everything out again on every change made the
    /// game of life's board of 64 chips step three times slower, and that
    /// of 256 five times (`cargo bench -p microsim-life --bench board`).
    fn set(&mut self, driver: DriverId, drive: Drive, time: Time) {
        let (net_id, index) = self.drivers[driver.0 as usize];
        if !self.touch(net_id, time) {
            return;
        }
        let net = &mut self.nets[net_id.0 as usize];
        let joins_before = net.joins();
        let before = std::mem::replace(&mut net.drivers[index].drive, drive);
        if before == Drive::HighZ
            && drive != Drive::HighZ
            && net.drivers[index].connection.is_none()
        {
            self.unpowered.push_back(Unpowered {
                net: net_id,
                time,
                component: net.drivers[index].component,
            });
        }
        if before != drive {
            let driver = &net.drivers[index];
            let connection = driver.connection;
            let (was, is) = (driver.effect(before), driver.effect(drive));
            if driver.on_rail.is_some() {
                net.own_rail.shorted -= u32::from(driver.shorts(before));
                net.own_rail.shorted += u32::from(driver.shorts(drive));
            }
            net.recount(was, is, connection);
        }
        if before == drive {
            return;
        }
        net.redriven |= net.is_unsolved() && (before == Drive::HighZ) != (drive == Drive::HighZ);
        let [stops, starts] = [before, drive].map(|drive| matches!(drive, Drive::Clock(_)));
        if stops || starts {
            self.clocks += u32::from(starts);
            self.clocks -= u32::from(stops);
            self.reclock(net_id);
        }
        let net = &mut self.nets[net_id.0 as usize];
        let (group, networked) = (net.group, net.resistors > 0);
        let mut keeps_wave = false;
        if group.is_none() {
            let wave = net.wave();
            keeps_wave = wave == net.track.last().1;
            net.track.note(wave, time);
        }
        if networked {
            self.spread(net_id, time);
        }
        let net = &self.nets[net_id.0 as usize];
        if let Some(group) = group {
            let group = &self.groups[group as usize];
            if let Some(mut potentials) = self.potentials.take() {
                potentials.group_place(group, self);
                self.potentials = OnceLock::from(potentials);
            }
            self.reread.add(&group.nets);
        } else if net.joined == 0 && !joins_before && !net.joins() {
            // Whether only its voltage may have changed, for its inputs.
            let keeps_level =
                keeps_wave && net.clocking.is_none() && ![before, drive].contains(&Drive::Unknown);
            self.leaf_place(net_id, keeps_level);
        } else {
            self.potentials.take();
            self.recheck.get_or_insert(time);
            if !self.inputs.is_empty() {
                self.reread = Reread::All;
            }
        }
    }

    /// Put the leaf `net` where its drivers put it now, and have its inputs
    /// read again if they may read anything else. With `keeps_level`, only its
    /// voltage has changed.
    fn leaf_place(&mut self, net: NetId, keeps_level: bool) {
        let state = &self.nets[net.index()];
        let has_inputs = !state.inputs.is_empty();
        let mut is_steady = false;
        if let Some(potentials) = self.potentials.get_mut() {
            let from = potentials.at(net);
            potentials.place(net, state);
            let to = potentials.at(net);
            is_steady = keeps_level && has_inputs && self.is_steady(net, from, to);
        }
        if has_inputs && !is_steady {
            self.reread.add(&[net]);
        }
    }

    /// End an instant: what the nets are now lasts until the next one.
    /// Every net that is now shorted, or contended, and was not when an
    /// instant last ended, is reported by [`Nets::short_take`] or
    /// [`Nets::contention_take`], and every driver that now carries more
    /// than its maximum current, and did not then, by
    /// [`Nets::overcurrent_take`].
    ///
    /// A short or a contention that does not last until the end of its
    /// instant lasts no time at all, so it does not count. One driver taking
    /// over as another lets go is none, whether in one batch or over several
    /// rounds of one instant.
    ///
    /// A clock that shorts its net in one half of its period does so from when
    /// it started.
    pub fn settle(&mut self) {
        let mut loaded = Vec::new();
        for net_id in self.unsettled.drain(..) {
            let net = &mut self.nets[net_id.0 as usize];
            if net.overs > 0 || net.is_loaded() {
                loaded.push(net_id);
            }
            net.unsettled = false;
            let (since, wave) = net.track.last();
            let shorted = wave.has(Level::Conflict);
            let settled = (shorted, net.contended.is_some());
            let (was_shorted, was_contended) = std::mem::replace(&mut net.settled, settled);
            if shorted && !was_shorted {
                self.shorts.push_back((net_id, since));
            }
            if let (Some(time), Some((by, component)), false) =
                (net.contended, net.contender(), was_contended)
            {
                self.contentions.push_back(Contention { net: net_id, time, by, component });
            }
        }
        let recheck = self.recheck.take();
        if recheck.is_some() {
            let nets = self.nets.iter().enumerate();
            let loaded_nets = nets.filter(|(_, net)| net.overs > 0 || net.is_loaded());
            loaded = loaded_nets.map(|(index, _)| NetId(index as u32)).collect();
        }
        if !loaded.is_empty() {
            self.currents_check(&loaded, recheck);
        }
    }

    /// Find the drivers of `nets` that carry more than their maximum current
    /// now and did not when an instant last ended, and forget those that no
    /// longer do. An overcurrent started with the last change of its net, or
    /// with `recheck`, if that was later.
    ///
    /// Only the currents of drivers of leaves are worked out: see
    /// [`Potentials::place`]. Drivers of other nets connect them as if
    /// through no resistance, so their currents are not known.
    fn currents_check(&mut self, nets: &[NetId], recheck: Option<Time>) {
        let potentials = self.potentials.get_or_init(|| Potentials::of(self));
        let mut changes = Vec::new();
        for &net_id in nets {
            let net = &self.nets[net_id.0 as usize];
            // Looking at the drivers one by one only where some carry too
            // much keeps a net with thousands of drivers cheap: doing so on
            // every net that carries current made the game of life's board
            // of 4096 cells, whose BUSY each cell drives, step 40% slower
            // (`cargo bench -p microsim-life --bench board`).
            let any_over = |&half: &Half| net.drives(half).1.any_over(net_id, half, potentials);
            if net.overs == 0 && (net.joined > 0 || !net.halves().iter().any(any_over)) {
                continue;
            }
            for (index, driver) in net.drivers.iter().enumerate() {
                let halves = if net.joined == 0 { net.halves() } else { &[] };
                let too_much =
                    halves.iter().filter_map(|&half| driver.overcurrent(net_id, half, potentials));
                let too_much = too_much.reduce(f64::max);
                if too_much.is_some() != driver.over {
                    changes.push((net_id, index, too_much.unwrap_or(0.0)));
                }
            }
        }
        for (net_id, index, amps) in changes {
            let net = &mut self.nets[net_id.0 as usize];
            let driver = &mut net.drivers[index];
            driver.over = !driver.over;
            if !driver.over {
                net.overs -= 1;
                continue;
            }
            net.overs += 1;
            self.overcurrents.push_back(Overcurrent {
                net: net_id,
                time: recheck.map_or(net.since, |recheck| recheck.max(net.since)),
                by: driver.push_pull.unwrap_or("a driver"),
                component: driver.component,
                amps,
            });
        }
    }

    /// A net that an instant ended shorted, with the time it started,
    /// oldest first: see [`Nets::settle`].
    pub fn short_take(&mut self) -> Option<(NetId, Time)> {
        self.shorts.pop_front()
    }

    /// The first change that was to be made before the last one of its net, or
    /// of what an input on it reads, since this was last called.
    ///
    /// Such a change is not made, or not on every net that it has to do with,
    /// so what the nets carry is not to be relied on from then on.
    pub fn disorder_take(&mut self) -> Option<Disorder> {
        self.disorder.take()
    }

    /// A driver without rails that began to drive, oldest first.
    ///
    /// A driver connects its net to one of its rails, and without them
    /// there is nothing to connect it to: see [`Nets::driver_add_on`].
    pub fn unpowered_take(&mut self) -> Option<Unpowered> {
        self.unpowered.pop_front()
    }

    /// A driver that an instant ended carrying more than its maximum
    /// current, and none ended so since it last did, oldest first: see
    /// [`Electrical::max_sink`].
    pub fn overcurrent_take(&mut self) -> Option<Overcurrent> {
        self.overcurrents.pop_front()
    }

    /// A net that an instant ended contended, oldest first: see
    /// [`Nets::push_pull`] and [`Nets::settle`].
    pub fn contention_take(&mut self) -> Option<Contention> {
        self.contentions.pop_front()
    }

    /// Ask for changes of this net to be reported by [`Nets::change_take`]:
    /// of its level, and of what an input on it reads.
    pub fn watch(&mut self, net: NetId) {
        self.nets[net.0 as usize].watched = true;
    }

    pub fn has_changes(&self) -> bool {
        !self.changed.is_empty()
    }

    /// The next watched net that changed, in the order of their first changes.
    /// A net that changed several times since it was last taken is there once.
    /// Look at its history for what happened.
    pub fn change_take(&mut self) -> Option<NetId> {
        let net = self.changed.pop_front()?;
        self.nets[net.index()].reported = false;
        Some(net)
    }

    /// How often the net's level, or what an input on it reads, has
    /// changed. Comparing two values tells whether anything happened on the
    /// net in between.
    ///
    /// Each edge of a clock is a change, and so is a clock that starts or
    /// stops, whatever level it does that at.
    #[inline]
    pub fn changes(&self, net: NetId) -> u64 {
        let state = &self.nets[net.index()];
        if state.ticks() { state.changes + self.running_edges(net) } else { state.changes }
    }

    /// How many edges the clocks on `net` have had that are not over.
    #[cold]
    fn running_edges(&self, net: NetId) -> u64 {
        self.ticking(net).map(|(since, wave)| wave.edges_between(since, self.now)).sum()
    }

    /// How often what the net carries, or what an input on it reads, has
    /// changed, other than by the edges of a clock: see [`Nets::wave`]. On a
    /// net whose level is not solved, such as a crystal's, a driver that starts
    /// or stops counts too.
    pub fn wave_changes(&self, net: NetId) -> u64 {
        self.nets[net.index()].waves
    }

    /// The clocks that `net` carries and that the inputs that read it read on
    /// it now, and since when.
    fn ticking(&self, net: NetId) -> impl Iterator<Item = (Time, Wave)> {
        let state = &self.nets[net.index()];
        let inputs = state.inputs.iter().map(|&input| &self.inputs[input as usize]);
        let inputs = inputs.filter(move |input| input.net == net).map(Input::last);
        // A supply may have thousands of inputs, and no clock on any.
        let waves = state.ticks().then(|| std::iter::once(state.track.last()).chain(inputs));
        waves.into_iter().flatten().filter(|(_, wave)| wave.clock().is_some())
    }

    /// The next edge after now of a clock on `net`, or of what an input on it
    /// reads.
    pub(super) fn next_edge(&self, net: NetId) -> Option<Time> {
        let clocks = self.ticking(net).filter_map(|(_, wave)| wave.clock());
        clocks.filter_map(|clock| clock.edge_after(self.now)).min()
    }

    /// What `net` carries now: a level, or a clock.
    pub fn wave(&self, net: NetId) -> Wave {
        self.nets[net.index()].track.last().1
    }

    /// What `net` carried at `time`, a level or a clock, with the times from
    /// which and until which it did. What it carries still has [`Time::MAX`] as
    /// its end.
    pub fn wave_at(&self, net: NetId, time: Time) -> (Range<Time>, Wave) {
        self.nets[net.index()].track.wave_at(time)
    }

    /// The components of the drivers that drive `net` low, high or to a
    /// voltage, each once, in the order their drivers were added: those of a
    /// short circuit, while there is one. A clock drives low and high.
    pub fn forcing(&self, net: NetId) -> Vec<ComponentId> {
        self.components_driving(net, |drive| {
            matches!(drive, Drive::Low | Drive::High | Drive::Voltage(_) | Drive::Clock(_))
        })
    }

    /// The components of the drivers that drive or pull `net` in any way,
    /// each once, in the order their drivers were added.
    pub fn driving(&self, net: NetId) -> Vec<ComponentId> {
        self.components_driving(net, |drive| drive != Drive::HighZ)
    }

    /// Whether `net` is taken to be held at a voltage whatever is on it: a
    /// source is on it, or it is a driver's rail.
    pub fn is_held(&self, net: NetId) -> bool {
        self.nets[net.0 as usize].joined > 0
    }

    /// The components of the drivers of `net` whose drive is one that `counts`,
    /// each once, in the order their drivers were added.
    fn components_driving(&self, net: NetId, counts: impl Fn(Drive) -> bool) -> Vec<ComponentId> {
        let net = &self.nets[net.0 as usize];
        let mut components = Vec::new();
        for driver in &net.drivers {
            if counts(driver.drive) && !components.contains(&driver.component) {
                components.push(driver.component);
            }
        }
        components
    }

    /// The component a driver belongs to.
    pub fn component_of(&self, driver: DriverId) -> ComponentId {
        self.driver(driver).component
    }

    /// What a driver contributes to its net.
    pub fn drive_of(&self, driver: DriverId) -> Drive {
        self.driver(driver).drive
    }

    /// What the net of `driver` keeps of it.
    fn driver(&self, driver: DriverId) -> &Driver {
        let (net, index) = self.drivers[driver.0 as usize];
        &self.nets[net.0 as usize].drivers[index]
    }

    /// How many drivers are attached to the net, driving or not.
    pub fn driver_count(&self, net: NetId) -> usize {
        self.nets[net.0 as usize].drivers.len()
    }

    /// How many components have a driver attached to the net, driving or not.
    /// One component can have several.
    pub fn component_count(&self, net: NetId) -> usize {
        let drivers = &self.nets[net.0 as usize].drivers;
        let first = |&(index, driver): &(usize, &Driver)| {
            drivers[..index].iter().all(|other| other.component != driver.component)
        };
        drivers.iter().enumerate().filter(first).count()
    }

    /// Whether anything is on `net` besides one driver, such as that of the pin
    /// that asks: another driver, or an element.
    pub fn is_shared(&self, net: NetId) -> bool {
        self.driver_count(net) > 1 || self.elements_on(net).next().is_some()
    }

    pub fn name(&self, net: NetId) -> &str {
        &self.nets[net.0 as usize].name
    }

    pub fn find(&self, name: &str) -> Option<NetId> {
        self.nets.iter().position(|net| net.name == name).map(|index| NetId(index as u32))
    }

    pub fn ids(&self) -> impl Iterator<Item = NetId> + use<> {
        (0..self.nets.len() as u32).map(NetId)
    }

    /// The current level.
    #[inline]
    pub fn level(&self, net: NetId) -> Level {
        self.nets[net.0 as usize].track.level(self.now)
    }

    /// The level at a past time.
    pub fn level_at(&self, net: NetId, time: Time) -> Level {
        self.nets[net.0 as usize].track.level_at(time)
    }

    /// The level just before `time`, leaving out a change at `time` itself,
    /// so that a sample does not depend on what else happens at the same
    /// instant.
    pub fn level_before(&self, net: NetId, time: Time) -> Level {
        self.nets[net.0 as usize].track.level_before(time)
    }

    /// The stretch of one level that `net` is in at `time`: when it began,
    /// time zero if the net had not changed by then, and the level.
    pub fn stretch_at(&self, net: NetId, time: Time) -> (Time, Level) {
        self.nets[net.0 as usize].track.stretch_at(time)
    }

    /// The changes of `net`'s level at times in `range`, oldest first.
    ///
    /// The level a net starts with at time zero is not a change.
    pub fn changes_in(&self, net: NetId, range: impl RangeBounds<Time>) -> Changes<'_> {
        self.nets[net.0 as usize].track.changes_in(range)
    }

    /// A cursor that has read the changes of `net` up to `time`.
    pub fn cursor(&self, net: NetId, time: Time) -> Cursor {
        Cursor { time, level: self.level_at(net, time) }
    }

    /// The changes of `net` after `cursor` and up to `now`, oldest first,
    /// with `cursor` moved on to `now`.
    ///
    /// A change at the cursor's time that came after it read there, in a
    /// later round of that instant, is one of them: the level there differs
    /// from what the cursor read.
    pub fn changes_since(
        &self,
        net: NetId,
        cursor: &mut Cursor,
        now: Time,
    ) -> impl DoubleEndedIterator<Item = Change> + use<'_> {
        self.nets[net.0 as usize].track.changes_since(cursor, now)
    }

    /// Every level the net has had, oldest first, starting at time zero.
    ///
    /// For tests. Models read with [`Nets::changes_in`],
    /// [`Nets::changes_since`], [`Nets::stretch_at`] and [`Nets::level_at`].
    ///
    /// # Panics
    ///
    /// If the net has carried a clock, which has no list of its levels.
    pub fn history(&self, net: NetId) -> &[(Time, Level)] {
        self.nets[net.0 as usize].track.list()
    }
}

#[cfg(test)]
mod analog_tests;
#[cfg(test)]
mod clock_tests;

#[cfg(test)]
mod tests {
    use std::ops::Bound;

    use super::*;

    /// The component every driver of these tests belongs to.
    const BENCH: ComponentId = ComponentId(0);

    #[test]
    fn the_components_that_drive_or_pull_a_net_are_each_given_once() {
        let mut nets = Nets::new();
        let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
        let net = nets.add("NET");
        for (component, drive) in
            [(3, Drive::PullUp), (1, Drive::HighZ), (2, Drive::Unknown), (3, Drive::Low)]
        {
            let driver =
                nets.driver_add_on(net, ComponentId(component), rails, Electrical::PLACEHOLDER);
            nets.drive(driver, drive, Time::ZERO);
        }
        assert_eq!(nets.driving(net), [ComponentId(3), ComponentId(2)]);
        assert_eq!(nets.forcing(net), [ComponentId(3)]);
    }

    #[test]
    fn a_supply_is_held_and_a_net_that_is_only_driven_is_not() {
        let mut nets = Nets::new();
        let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
        let (net, battery) = (nets.add("NET"), nets.add("BAT"));
        nets.driver_add_on(net, BENCH, rails, Electrical::PLACEHOLDER);
        nets.source_add(battery, rails.gnd, 3.0);
        let held = [rails.vcc, rails.gnd, net, battery].map(|net| nets.is_held(net));
        assert_eq!(held, [true, true, false, true]);
    }

    /// The level of a net with drivers driving these.
    fn resolve(drives: &[Drive]) -> Level {
        let mut counts = Counts::default();
        for &drive in drives {
            counts.add(drive);
        }
        super::resolve(&counts)
    }

    #[test]
    fn strong_beats_weak_and_opposing_strong_drivers_conflict() {
        use Drive::*;
        assert_eq!(resolve(&[]), Level::Floating);
        assert_eq!(resolve(&[HighZ, HighZ]), Level::Floating);
        assert_eq!(resolve(&[PullUp, HighZ]), Level::High);
        assert_eq!(resolve(&[PullDown]), Level::Low);
        assert_eq!(resolve(&[PullUp, PullDown]), Level::Unknown, "which depends on the reader");
        assert_eq!(resolve(&[PullUp, Low]), Level::Low);
        assert_eq!(resolve(&[PullDown, High, HighZ]), Level::High);
        assert_eq!(resolve(&[High, High]), Level::High);
        assert_eq!(resolve(&[High, Low, PullUp]), Level::Conflict);
        assert_eq!(resolve(&[Unknown, PullUp]), Level::Unknown);
        assert_eq!(resolve(&[Unknown, Low]), Level::Unknown, "not known to oppose: no short");
        assert_eq!(resolve(&[Unknown, High, HighZ]), Level::Unknown);
        assert_eq!(resolve(&[Unknown, High, Low]), Level::Conflict);
    }

    /// A net that is the own rail of a driver on it is at that rail while
    /// the driver pulls it either way or does not drive.
    #[test]
    fn a_pin_tied_to_its_own_rail_is_at_that_rail_whatever_its_pull() {
        for drive in [Drive::HighZ, Drive::PullDown, Drive::PullUp] {
            let mut nets = Nets::new();
            let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
            for (net, level) in [(rails.vcc, Level::High), (rails.gnd, Level::Low)] {
                let pin = nets.driver_add_on(net, BENCH, rails, Electrical::PLACEHOLDER);
                nets.drive(pin, drive, Time::from_ns(10));
                assert_eq!(nets.level(net), level, "{drive:?}");
                assert_eq!(nets.history(net), [(Time::ZERO, level)], "{drive:?}");
            }
        }
    }

    /// An output that forces its own rail to its other rail shorts them, until
    /// it lets go.
    #[test]
    fn an_output_that_drives_its_own_rail_the_other_way_is_a_short() {
        let mut nets = Nets::new();
        let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
        for (net, right, wrong) in
            [(rails.vcc, Drive::High, Drive::Low), (rails.gnd, Drive::Low, Drive::High)]
        {
            let pin = nets.driver_add_on(net, BENCH, rails, Electrical::PLACEHOLDER);
            nets.drive(pin, right, Time::from_ns(10));
            nets.settle();
            assert_eq!(nets.short_take(), None);
            nets.drive(pin, wrong, Time::from_ns(20));
            nets.settle();
            assert_eq!(nets.short_take(), Some((net, Time::from_ns(20))));
            nets.drive(pin, Drive::HighZ, Time::from_ns(30));
            assert_ne!(nets.level(net), Level::Conflict);
        }
    }

    /// A component's supply that another component switches follows the switch,
    /// also with a pin of the component tied to it.
    #[test]
    fn a_switched_supply_with_a_pin_tied_to_it_follows_the_switch() {
        let mut nets = Nets::new();
        let board = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
        let part = Rails { vcc: nets.add("PART VCC"), gnd: board.gnd };
        let switch = nets.driver_add_on(part.vcc, BENCH, board, Electrical::PLACEHOLDER);
        let pin = nets.driver_add_on(part.vcc, BENCH, part, Electrical::PLACEHOLDER);
        nets.drive(pin, Drive::PullDown, Time::ZERO);
        nets.drive(switch, Drive::High, Time::from_ns(10));
        assert_eq!(nets.level(part.vcc), Level::High);
        assert_eq!(nets.voltage(part.vcc, board.vcc), Some(0.0));
        nets.drive(switch, Drive::Low, Time::from_ns(20));
        assert_eq!(nets.level(part.vcc), Level::Low);
        assert_eq!(nets.voltage(part.vcc, board.gnd), Some(0.0));
    }

    #[test]
    fn a_component_has_had_power_or_been_without_since_its_supplies_last_changed() {
        let mut nets = Nets::new();
        let [vcc, avcc, gnd] = ["VCC", "AVCC", "GND"].map(|name| nets.add(name));
        let sources = [vcc, avcc].map(|supply| nets.source_add(supply, gnd, 0.0));
        let part = ComponentId(1);
        nets.power_from(part, &[vcc, avcc], gnd, Time::ZERO);
        assert_eq!(nets.power_since(BENCH), None, "nothing checks its power");
        assert_eq!(nets.power_since(part), Some(Time::ZERO));
        nets.source_set(sources[0], 5.0, Time::from_ns(10));
        assert_eq!(nets.power_since(part), Some(Time::from_ns(10)));
        nets.source_set(sources[1], 5.0, Time::from_ns(20));
        nets.source_set(sources[0], 0.0, Time::from_ns(30));
        assert!(nets.is_powered(part));
        assert_eq!(nets.power_since(part), Some(Time::from_ns(30)));
    }

    /// What a driver's net carries changes with any of its drivers.
    #[test]
    fn a_driver_s_net_last_changed_with_whichever_driver_changed_it() {
        let mut nets = Nets::new();
        let net = nets.add("NET");
        let [first, second] = [0, 1].map(|_| nets.driver_add(net, BENCH, Electrical::PLACEHOLDER));
        nets.drive(first, Drive::High, Time::from_ns(10));
        assert_eq!(nets.last_change_of(first), Time::from_ns(10));
        nets.drive(second, Drive::PullDown, Time::from_ns(20));
        assert_eq!(nets.last_change_of(first), Time::from_ns(10), "the net stays high");
        nets.drive(second, Drive::Low, Time::from_ns(30));
        assert_eq!(nets.last_change_of(first), Time::from_ns(30));
    }

    /// A held net that no driver gives a level passes on, through a resistor,
    /// the level of the end of a supply that it is. One that is the VCC of one
    /// component and the GND of another is neither.
    #[test]
    fn a_resistor_to_a_held_net_pulls_to_the_end_of_a_supply_that_it_is() {
        let mut nets = Nets::new();
        let [vcc, mid, gnd, high, low, between] =
            ["VCC", "MID", "GND", "HIGH", "LOW", "BETWEEN"].map(|name| nets.add(name));
        nets.source_add(vcc, gnd, 5.0);
        let [upper, lower] = [ComponentId(1), ComponentId(2)];
        for (component, rails) in [
            (BENCH, Rails { vcc, gnd }),
            (upper, Rails { vcc, gnd: mid }),
            (lower, Rails { vcc: mid, gnd }),
        ] {
            let unused = nets.add("UNUSED");
            nets.driver_add_on(unused, component, rails, Electrical::PLACEHOLDER);
        }
        // On no rails, so that none is taken for a pull.
        let resistors = ComponentId(3);
        for ends in [[high, vcc], [low, gnd], [between, mid]] {
            let resistance = crate::units::Resistance::from_ohms(1_000);
            nets.element_add(resistors, Element::Resistor { ends, resistance }, Time::ZERO);
        }
        let levels = [high, low, between].map(|net| nets.level(net));
        assert_eq!(levels, [Level::High, Level::Low, Level::Unknown]);
    }

    #[test]
    fn only_a_low_or_high_level_is_a_bit() {
        assert_eq!(Level::Low.bit(), Some(false));
        assert_eq!(Level::High.bit(), Some(true));
        for level in [Level::Floating, Level::Unknown, Level::Conflict] {
            assert_eq!(level.bit(), None, "{level:?}");
        }
    }

    /// The components that force a net are those of drivers driving it low
    /// or high, each once: they are what a short names.
    #[test]
    fn the_components_forcing_a_net_drive_it_low_or_high() {
        let mut nets = Nets::new();
        let net = nets.add("BUS");
        let [a, b, c, d] = [0, 1, 2, 3].map(ComponentId);
        for (component, drive) in [
            (a, Drive::High),
            (a, Drive::High),
            (b, Drive::Low),
            (c, Drive::PullUp),
            (d, Drive::HighZ),
        ] {
            let driver = nets.driver_add(net, component, Electrical::PLACEHOLDER);
            nets.drive(driver, drive, Time::ZERO);
        }
        assert_eq!(nets.forcing(net), [a, b]);
    }

    /// A net driven high at 10 ns, low at 20 ns and high at 30 ns.
    fn three_changes() -> (Nets, NetId) {
        let mut nets = Nets::new();
        let net = nets.add("CLK");
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        for (drive, ns) in [(Drive::High, 10), (Drive::Low, 20), (Drive::High, 30)] {
            nets.drive(driver, drive, Time::from_ns(ns));
        }
        (nets, net)
    }

    /// The times of the changes of `net` in `range`.
    fn times(nets: &Nets, net: NetId, range: impl RangeBounds<Time>) -> Vec<u64> {
        nets.changes_in(net, range).map(|change| change.time.as_ps() / 1000).collect()
    }

    #[test]
    fn the_changes_in_a_range_are_those_at_times_within_it() {
        let (nets, net) = three_changes();
        let ns = Time::from_ns;
        assert_eq!(times(&nets, net, ..), [10, 20, 30]);
        assert_eq!(times(&nets, net, ns(10)..ns(30)), [10, 20]);
        assert_eq!(times(&nets, net, ns(10)..=ns(30)), [10, 20, 30]);
        assert_eq!(times(&nets, net, (Bound::Excluded(ns(10)), Bound::Unbounded)), [20, 30]);
        assert_eq!(times(&nets, net, ..=ns(25)), [10, 20]);
        assert_eq!(times(&nets, net, ns(21)..ns(29)), Vec::<u64>::new());
        assert_eq!(times(&nets, net, ns(31)..), Vec::<u64>::new());
        assert_eq!(times(&nets, net, ns(30)..ns(10)), Vec::<u64>::new());
    }

    #[test]
    fn a_change_gives_the_level_before_it_and_after_it() {
        let (nets, net) = three_changes();
        let changes: Vec<_> = nets.changes_in(net, ..).collect();
        assert_eq!(
            changes[..2],
            [
                Change { time: Time::from_ns(10), from: Level::Floating, to: Level::High },
                Change { time: Time::from_ns(20), from: Level::High, to: Level::Low },
            ]
        );
        assert_eq!(
            nets.changes_in(net, ..=Time::from_ns(25)).next_back(),
            Some(Change { time: Time::from_ns(20), from: Level::High, to: Level::Low }),
            "the last change by a time"
        );
        let mut both = nets.changes_in(net, ..);
        assert_eq!(both.next().map(|c| c.time), Some(Time::from_ns(10)));
        assert_eq!(both.next_back().map(|c| c.time), Some(Time::from_ns(30)));
        assert_eq!(both.next().map(|c| c.time), Some(Time::from_ns(20)));
        assert_eq!(both.next_back(), None);
    }

    #[test]
    fn the_level_a_net_starts_with_is_no_change() {
        let mut nets = Nets::new();
        let net = nets.add("IDLE");
        assert_eq!(nets.changes_in(net, ..).count(), 0);
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::High, Time::ZERO);
        assert_eq!(nets.changes_in(net, ..).count(), 0, "driven before time began");
        assert_eq!(nets.stretch_at(net, Time::from_ns(5)), (Time::ZERO, Level::High));
    }

    #[test]
    fn a_stretch_is_the_level_at_a_time_and_when_it_began() {
        let (nets, net) = three_changes();
        let ns = Time::from_ns;
        assert_eq!(nets.stretch_at(net, ns(5)), (Time::ZERO, Level::Floating));
        assert_eq!(nets.stretch_at(net, ns(20)), (ns(20), Level::Low));
        assert_eq!(nets.stretch_at(net, ns(29)), (ns(20), Level::Low));
        assert_eq!(nets.stretch_at(net, ns(99)), (ns(30), Level::High));
    }

    #[test]
    fn the_level_before_a_time_leaves_out_a_change_at_it() {
        let (nets, net) = three_changes();
        let ns = Time::from_ns;
        assert_eq!(nets.level_before(net, ns(20)), Level::High);
        assert_eq!(nets.level_at(net, ns(20)), Level::Low);
        assert_eq!(nets.level_before(net, ns(21)), Level::Low);
        assert_eq!(nets.level_before(net, Time::ZERO), Level::Floating);
    }

    #[test]
    fn a_cursor_reads_each_change_once() {
        let (nets, net) = three_changes();
        let ns = Time::from_ns;
        let mut cursor = nets.cursor(net, ns(10));
        let read = |cursor: &mut Cursor, now| {
            nets.changes_since(net, cursor, now)
                .map(|change| change.time.as_ps() / 1000)
                .collect::<Vec<_>>()
        };
        assert_eq!(read(&mut cursor, ns(25)), [20]);
        assert_eq!(cursor.time(), ns(25));
        assert_eq!(read(&mut cursor, ns(25)), Vec::<u64>::new());
        assert_eq!(read(&mut cursor, ns(30)), [30]);
        assert_eq!(read(&mut cursor, ns(99)), Vec::<u64>::new());
    }

    /// A change at the time a cursor read up to, in a later round of that
    /// instant, comes after the cursor read there.
    #[test]
    fn a_cursor_reads_a_change_that_came_later_at_its_time() {
        let mut nets = Nets::new();
        let net = nets.add("ACK");
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::Low, Time::ZERO);
        let ns = Time::from_ns;
        let mut cursor = nets.cursor(net, ns(10));
        nets.drive(driver, Drive::High, ns(10));
        let changes: Vec<_> = nets.changes_since(net, &mut cursor, ns(20)).collect();
        assert_eq!(changes, [Change { time: ns(10), from: Level::Low, to: Level::High }]);
        assert_eq!(nets.changes_since(net, &mut cursor, ns(30)).count(), 0);
        let mut start = Cursor::START;
        let changes: Vec<_> = nets.changes_since(net, &mut start, ns(5)).collect();
        assert_eq!(changes, [Change { time: Time::ZERO, from: Level::Floating, to: Level::Low }]);
    }

    #[test]
    fn every_driver_counts_whether_it_drives_or_not() {
        let mut nets = Nets::new();
        let net = nets.add("BUS");
        let other = nets.add("OTHER");
        assert_eq!(nets.driver_count(net), 0);
        nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        let pulling = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive(pulling, Drive::PullUp, Time::ZERO);
        nets.driver_add(other, BENCH, Electrical::PLACEHOLDER);
        assert_eq!(nets.driver_count(net), 2);
    }

    #[test]
    fn a_component_counts_once_however_many_drivers_it_has() {
        let mut nets = Nets::new();
        let net = nets.add("BUS");
        assert_eq!(nets.component_count(net), 0);
        for (component, count) in [(BENCH, 1), (BENCH, 1), (ComponentId(1), 2), (BENCH, 2)] {
            nets.driver_add(net, component, Electrical::PLACEHOLDER);
            assert_eq!(nets.component_count(net), count);
        }
    }

    #[test]
    fn history_records_only_real_changes() {
        let mut nets = Nets::new();
        let net = nets.add("SDA");
        let pull_up = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        let device = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        assert_eq!(nets.find("SDA"), Some(net));
        assert_eq!(nets.find("SCL"), None);

        nets.drive(pull_up, Drive::PullUp, Time::ZERO);
        nets.drive(device, Drive::Low, Time::from_ns(10));
        nets.drive(device, Drive::Low, Time::from_ns(15)); // no change
        nets.drive(device, Drive::HighZ, Time::from_ns(20));
        assert_eq!(nets.level(net), Level::High);
        assert_eq!(
            nets.history(net),
            [
                (Time::ZERO, Level::High),
                (Time::from_ns(10), Level::Low),
                (Time::from_ns(20), Level::High)
            ]
        );

        assert_eq!(nets.level_at(net, Time::from_ns(9)), Level::High);
        assert_eq!(nets.level_at(net, Time::from_ns(10)), Level::Low);
        assert_eq!(nets.level_at(net, Time::from_ns(19)), Level::Low);
        assert_eq!(nets.level_at(net, Time::from_secs(1)), Level::High);
    }

    #[test]
    fn changes_at_the_same_instant_collapse() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let a = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        let b = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive(a, Drive::Low, Time::from_ns(5));
        // A glitch with zero width leaves no trace.
        nets.drive(a, Drive::High, Time::from_ns(8));
        nets.drive(a, Drive::Low, Time::from_ns(8));
        assert_eq!(
            nets.history(net),
            [(Time::ZERO, Level::Floating), (Time::from_ns(5), Level::Low)]
        );
        // Two drivers switching together: only the final level is recorded.
        nets.drive(a, Drive::HighZ, Time::from_ns(9));
        nets.drive(b, Drive::High, Time::from_ns(9));
        assert_eq!(nets.history(net).last(), Some(&(Time::from_ns(9), Level::High)));
        assert_eq!(nets.history(net).len(), 3);
    }

    /// One driver letting go while another takes over, in one batch: the
    /// net passes through Floating or Conflict only because the changes are
    /// applied one at a time, so in either order it has not changed.
    #[test]
    fn a_handover_within_one_batch_is_no_change_in_either_order() {
        for handover in [[(0, Drive::HighZ), (1, Drive::Low)], [(1, Drive::Low), (0, Drive::HighZ)]]
        {
            let mut nets = Nets::new();
            let net = nets.add("N");
            let drivers = [
                nets.driver_add(net, BENCH, Electrical::PLACEHOLDER),
                nets.driver_add(net, BENCH, Electrical::PLACEHOLDER),
            ];
            nets.watch(net);
            nets.drive(drivers[0], Drive::Low, Time::ZERO);
            assert_eq!((nets.changes(net), nets.change_take()), (1, Some(net)));

            let at = Time::from_ns(10);
            nets.drive_together(handover.map(|(i, drive)| (drivers[i], drive, at)));
            assert_eq!(nets.changes(net), 1, "order {handover:?}");
            assert_eq!(nets.change_take(), None, "order {handover:?}");
            assert_eq!(nets.history(net), [(Time::ZERO, Level::Low)]);
        }
    }

    /// A short is reported when an instant ends with it, at the time it
    /// started. One that a later batch of its instant resolves lasts no
    /// time, and one that lasts is not reported again for ending and
    /// starting again within an instant.
    #[test]
    fn a_short_is_reported_when_an_instant_ends_with_it() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let (a, b) = (
            nets.driver_add(net, BENCH, Electrical::PLACEHOLDER),
            nets.driver_add(net, BENCH, Electrical::PLACEHOLDER),
        );
        nets.drive(a, Drive::Low, Time::ZERO);
        nets.drive(b, Drive::High, Time::from_ns(5));
        assert_eq!(nets.short_take(), None, "not before the instant ends");
        nets.drive(b, Drive::Low, Time::from_ns(5));
        nets.settle();
        assert_eq!(nets.short_take(), None);

        nets.drive(b, Drive::High, Time::from_ns(10));
        nets.settle();
        assert_eq!(nets.short_take(), Some((net, Time::from_ns(10))));
        nets.drive(b, Drive::Low, Time::from_ns(15));
        nets.drive(b, Drive::High, Time::from_ns(15));
        nets.settle();
        assert_eq!(nets.short_take(), None);
    }

    /// The same two drives as separate batches are two rounds: whoever
    /// looked in between saw the net float, so both changes count.
    #[test]
    fn a_handover_over_two_batches_is_two_changes() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let (a, b) = (
            nets.driver_add(net, BENCH, Electrical::PLACEHOLDER),
            nets.driver_add(net, BENCH, Electrical::PLACEHOLDER),
        );
        nets.drive(a, Drive::Low, Time::ZERO);
        nets.drive(a, Drive::HighZ, Time::from_ns(10));
        nets.drive(b, Drive::Low, Time::from_ns(10));
        assert_eq!(nets.changes(net), 3);
    }

    /// A batch with changes at different times: each instant is a batch of
    /// its own, so a pulse with width is two changes.
    #[test]
    fn changes_at_different_times_in_one_call_are_separate_batches() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive_together([
            (driver, Drive::High, Time::from_ns(1)),
            (driver, Drive::Low, Time::from_ns(2)),
        ]);
        assert_eq!(nets.changes(net), 2);
    }

    #[test]
    fn only_watched_nets_report_changes() {
        let mut nets = Nets::new();
        let (quiet, watched) = (nets.add("A"), nets.add("B"));
        let (quiet_driver, watched_driver) = (
            nets.driver_add(quiet, BENCH, Electrical::PLACEHOLDER),
            nets.driver_add(watched, BENCH, Electrical::PLACEHOLDER),
        );
        nets.watch(watched);
        nets.drive(quiet_driver, Drive::High, Time::ZERO);
        nets.drive(watched_driver, Drive::High, Time::ZERO);
        nets.drive(watched_driver, Drive::High, Time::from_ns(1)); // not a change
        nets.drive(watched_driver, Drive::Low, Time::from_ns(2));
        assert!(nets.has_changes());
        assert_eq!(nets.change_take(), Some(watched));
        assert_eq!(nets.change_take(), None);
    }

    /// An edge on a net is a change of its own level, and one of what each
    /// input on it reads.
    #[test]
    fn a_net_is_reported_once_until_it_is_taken() {
        let mut nets = Nets::new();
        let [vcc, gnd, first, second] = ["VCC", "GND", "A", "B"].map(|name| nets.add(name));
        nets.source_add(vcc, gnd, 5.0);
        let rails = Rails { vcc, gnd };
        let drivers = [first, second]
            .map(|net| nets.driver_add_on(net, BENCH, rails, Electrical::PLACEHOLDER));
        nets.crossing_add(first, gnd, 2.5, Time::ZERO);
        nets.watch(first);
        nets.watch(second);
        let changes = nets.changes(first);
        nets.drive(drivers[0], Drive::High, Time::from_ns(1));
        assert_eq!(nets.changes(first), changes + 2);
        nets.drive(drivers[1], Drive::High, Time::from_ns(2));
        nets.drive(drivers[0], Drive::Low, Time::from_ns(3));
        assert_eq!([(); 3].map(|()| nets.change_take()), [Some(first), Some(second), None]);
        nets.drive(drivers[0], Drive::High, Time::from_ns(4));
        assert_eq!([(); 2].map(|()| nets.change_take()), [Some(first), None]);
    }

    #[test]
    fn a_net_driven_in_its_past_stays_as_it_is_and_says_so() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::High, Time::from_ns(5));
        assert_eq!(nets.disorder_take(), None);
        for ns in [4, 3] {
            nets.drive(driver, Drive::Low, Time::from_ns(ns));
        }
        let (time, last) = (Time::from_ns(4), Time::from_ns(5));
        assert_eq!(nets.disorder_take(), Some(Disorder { net, time, last }), "the first");
        assert_eq!(nets.disorder_take(), None);
        assert_eq!(nets.history(net).len(), 2);
    }

    /// An element with an earlier time than the last change of its net.
    #[test]
    fn an_element_added_in_the_past_of_its_net_is_not_put_into_its_history() {
        let mut nets = Nets::new();
        let [net, other] = ["N", "OTHER"].map(|name| nets.add(name));
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::High, Time::from_ns(5));
        let capacitance = crate::units::Capacitance::from_nf(100);
        let element = Element::Capacitor { ends: [net, other], capacitance };
        nets.element_add(BENCH, element, Time::from_ns(4));
        let (time, last) = (Time::from_ns(4), Time::from_ns(5));
        assert_eq!(nets.disorder_take(), Some(Disorder { net, time, last }));
        assert_eq!(nets.history(net).len(), 2);
    }
}
