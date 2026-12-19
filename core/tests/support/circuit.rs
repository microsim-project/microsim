//! Random circuits for the property tests.
//!
//! A circuit is data: nets, each driven by at most one oscillator, gate,
//! flip-flop or buffer, with pulls on some and stimuli from outside on others.
//! So it can be built more than once, in any order, and run in one go or in
//! parts.
//!
//! Times fall on a grid of 10 ns, so that events often meet at one instant.
//! Gates and buffers with no delay settle over several rounds of one instant,
//! and are devices like the flip-flops, so that devices run in one round
//! together.

use std::collections::{BTreeMap, VecDeque};

use microsim_core::Fault;
use microsim_core::finding::{Finding, FindingKind};
use microsim_core::sim::net::Resistances;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Rails};
use microsim_core::sim::{Device, DeviceCx, Id, Sim, Stop, TaskCx, Time, first};
use microsim_core::vcd;
use proptest::prelude::*;

/// How far a run goes.
pub const END: Time = Time::from_us(20);

/// The grid that times fall on, in ns.
const GRID: u64 = 10;

/// A time on the grid, from a number of steps of it.
fn grid(steps: std::ops::RangeInclusive<u64>) -> impl Strategy<Value = u64> {
    steps.prop_map(|steps| steps * GRID)
}

/// Times up to [`END`], on the grid.
pub fn time() -> impl Strategy<Value = Time> {
    grid(0..=END.as_ps() / 1000 / GRID).prop_map(Time::from_ns)
}

/// What drives a net.
#[derive(Clone, Debug)]
pub enum Source {
    /// Low until `phase` ns, then toggles every `half` ns.
    Oscillator { half: u64, phase: u64 },
    /// Drives `op` of nets `a` and `b`, `delay` ns after either changes. A
    /// task.
    Gate { op: Op, a: usize, b: usize, delay: u64 },
    /// Drives what net `d` was at a rising edge of net `clk`, `delay` ns
    /// after it. A device.
    Flop { clk: usize, d: usize, delay: u64 },
    /// Drives `op` of nets `a` and `b` in the round after either changes, at
    /// the same instant. A device.
    Logic { op: Op, a: usize, b: usize },
    /// Drives what net `a` is while net `en` is high, and lets go otherwise,
    /// in the round after either changes. A device.
    Buffer { en: usize, a: usize },
}

#[derive(Clone, Copy, Debug)]
pub enum Op {
    And,
    Or,
    Xor,
    Nand,
}

impl Op {
    fn apply(self, a: bool, b: bool) -> bool {
        match self {
            Op::And => a && b,
            Op::Or => a || b,
            Op::Xor => a != b,
            Op::Nand => !(a && b),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Net {
    pub source: Option<Source>,
    /// [`Drive::PullUp`] or [`Drive::PullDown`], if the net has a pull.
    pub pull: Option<Drive>,
}

/// A drive from outside at some time, from a probe on the net.
#[derive(Clone, Debug)]
pub struct Stimulus {
    pub net: usize,
    pub time: Time,
    pub drive: Drive,
    /// Whether it forces a net that has a source. Most stimuli on such a net
    /// only pull it, as forcing it is usually a short.
    pub force: bool,
}

/// Nets with what drives them, and stimuli.
#[derive(Clone, Debug)]
pub struct Circuit {
    pub nets: Vec<Net>,
    pub stimuli: Vec<Stimulus>,
}

/// Circuits of one to eight nets.
pub fn circuit() -> impl Strategy<Value = Circuit> {
    (1..=8usize).prop_flat_map(|count| {
        let op = prop_oneof![Just(Op::And), Just(Op::Or), Just(Op::Xor), Just(Op::Nand)];
        let source = prop_oneof![
            (grid(1..=50), grid(0..=50))
                .prop_map(|(half, phase)| Source::Oscillator { half, phase }),
            (op.clone(), 0..count, 0..count, grid(1..=50))
                .prop_map(|(op, a, b, delay)| Source::Gate { op, a, b, delay }),
            (0..count, 0..count, grid(1..=20)).prop_map(|(clk, d, delay)| Source::Flop {
                clk,
                d,
                delay
            }),
            (op, 0..count, 0..count).prop_map(|(op, a, b)| Source::Logic { op, a, b }),
            (0..count, 0..count).prop_map(|(en, a)| Source::Buffer { en, a }),
        ];
        let pull = prop::option::of(prop_oneof![Just(Drive::PullUp), Just(Drive::PullDown)]);
        let net = (prop::option::weighted(0.7, source), pull)
            .prop_map(|(source, pull)| Net { source, pull });
        let drive = prop_oneof![
            Just(Drive::HighZ),
            Just(Drive::PullDown),
            Just(Drive::PullUp),
            Just(Drive::Low),
            Just(Drive::High),
            Just(Drive::Unknown),
        ];
        let stimulus = (0..count, time(), drive, prop::bool::weighted(0.1))
            .prop_map(|(net, time, drive, force)| Stimulus { net, time, drive, force });
        (prop::collection::vec(net, count), prop::collection::vec(stimulus, 0..=8))
            .prop_map(|(nets, stimuli)| Circuit { nets, stimuli })
    })
}

impl Circuit {
    /// The contentions a run should find, as the net's name and the time
    /// each starts, sorted. It takes what the run left, and only instants
    /// for which `settled` holds count.
    ///
    /// Every source is a push-pull output. Once it has driven its net, it
    /// forces it: from the start, a flip-flop from the first edge it passes
    /// on, and a buffer while its enable is high. A probe is no push-pull
    /// output, and forces a net with a source only with a stimulus that
    /// forces. So such a net is contended at an instant when its source
    /// forces it and the probe's last stimulus up to then forces.
    pub fn contentions(
        &self,
        run: &Outcome,
        settled: impl Fn(Time) -> bool,
    ) -> Vec<(String, Time)> {
        let forces = |drive| matches!(drive, Drive::Low | Drive::High | Drive::Unknown);
        let level_at = |net: usize, time: Time| {
            let (history, _) = &run.nets[&format!("N{net}")];
            history.iter().rev().find(|&&(at, _)| at <= time).map(|&(_, level)| level)
        };
        let mut found = Vec::new();
        for (i, net) in self.nets.iter().enumerate() {
            let mut instants = vec![Time::ZERO];
            let source_forces: Box<dyn Fn(Time) -> bool> = match net.source {
                None => continue,
                Some(Source::Flop { delay, .. }) => {
                    let from = run.flops[&i].first().map(|&edge| edge + Time::from_ns(delay));
                    instants.extend(from);
                    Box::new(move |time| from.is_some_and(|from| time >= from))
                }
                Some(Source::Buffer { en, .. }) => {
                    let (history, _) = &run.nets[&format!("N{en}")];
                    instants.extend(history.iter().map(|&(time, _)| time));
                    Box::new(move |time| level_at(en, time) == Some(Level::High))
                }
                Some(_) => Box::new(|_| true),
            };
            // The stimuli of one instant are applied in the order they were
            // scheduled, so the last of them counts.
            let mut probe = BTreeMap::new();
            for stimulus in self.stimuli.iter().filter(|stimulus| stimulus.net == i) {
                probe.insert(stimulus.time, stimulus.force && forces(stimulus.drive));
            }
            instants.extend(probe.keys());
            instants.sort();
            instants.dedup();
            let mut was = false;
            for time in instants.into_iter().filter(|&time| settled(time)) {
                let probing = probe.range(..=time).next_back().is_some_and(|(_, &on)| on);
                let is = source_forces(time) && probing;
                if is && !was {
                    found.push((format!("N{i}"), time));
                }
                was = is;
            }
        }
        found.sort_by(|a, b| (a.1, &a.0).cmp(&(b.1, &b.0)));
        found
    }
}

/// Circuits with more stimuli that force a net with a source, at the
/// instants its oscillators change: there a stimulus meets what changes in
/// the rounds after it.
pub fn edgy() -> impl Strategy<Value = Circuit> {
    circuit().prop_flat_map(|circuit| {
        let mut edges = Vec::new();
        for net in &circuit.nets {
            if let Some(Source::Oscillator { half, phase }) = net.source {
                edges.extend((phase..=END.as_ps() / 1000).step_by(half as usize));
            }
        }
        let sourced: Vec<usize> =
            (0..circuit.nets.len()).filter(|&i| circuit.nets[i].source.is_some()).collect();
        let drive = prop_oneof![Just(Drive::HighZ), Just(Drive::Low), Just(Drive::High)];
        let stimulus = (any::<prop::sample::Index>(), any::<prop::sample::Index>(), drive);
        let count = if edges.is_empty() || sourced.is_empty() { 0..=0 } else { 1..=8 };
        (Just(circuit), prop::collection::vec(stimulus, count)).prop_map(
            move |(mut circuit, stimuli)| {
                for (net, time, drive) in stimuli {
                    circuit.stimuli.push(Stimulus {
                        net: *net.get(&sourced),
                        time: Time::from_ns(*time.get(&edges)),
                        drive,
                        force: true,
                    });
                }
                circuit
            },
        )
    })
}

/// A circuit with an order to build its nets in.
pub fn shuffled() -> impl Strategy<Value = (Circuit, Vec<usize>)> {
    circuit().prop_flat_map(|circuit| {
        let order: Vec<usize> = (0..circuit.nets.len()).collect();
        (Just(circuit), Just(order).prop_shuffle())
    })
}

/// A flip-flop: on a rising edge of `clk` it notes `d`, and drives it on `q`
/// `delay` later.
pub struct Flop {
    clk: NetId,
    d: NetId,
    q: DriverId,
    delay: Time,
    clk_was: Level,
    /// What to drive, and when, oldest first.
    pending: VecDeque<(Time, Drive)>,
    /// The rising edges it saw.
    pub edges: Vec<Time>,
}

impl Device for Flop {
    fn poll(&mut self, cx: &mut DeviceCx) {
        let clk = cx.nets.level(self.clk);
        if clk == Level::High && self.clk_was != Level::High {
            let d = cx.nets.level(self.d);
            if let Some(kind) = unclear(d) {
                cx.report(Finding {
                    kind,
                    net: Some(self.d),
                    time: cx.time,
                    by: "D",
                    component: (),
                });
            }
            self.pending.push_back((cx.time + self.delay, drive_of(d.bit())));
            self.edges.push(cx.time);
        }
        self.clk_was = clk;
        while let Some(&(time, drive)) = self.pending.front() {
            if time > cx.time {
                cx.wake_at(time);
                break;
            }
            self.pending.pop_front();
            cx.drive(self.q, drive);
        }
    }
}

/// A gate with no delay.
pub struct Logic {
    op: Op,
    a: NetId,
    b: NetId,
    y: DriverId,
}

impl Device for Logic {
    fn poll(&mut self, cx: &mut DeviceCx) {
        let mut input = |net, by| {
            let level = cx.nets.level(net);
            if let Some(kind) = unclear(level) {
                cx.report(Finding { kind, net: Some(net), time: cx.time, by, component: () });
            }
            level.bit()
        };
        let y = match (input(self.a, "A"), input(self.b, "B")) {
            (Some(a), Some(b)) => Some(self.op.apply(a, b)),
            _ => None,
        };
        cx.drive(self.y, drive_of(y));
    }
}

/// A tri-state buffer with no delay.
pub struct Buffer {
    en: NetId,
    a: NetId,
    y: DriverId,
}

impl Device for Buffer {
    fn poll(&mut self, cx: &mut DeviceCx) {
        let drive = match cx.nets.level(self.en) {
            Level::High => drive_of(cx.nets.level(self.a).bit()),
            _ => Drive::HighZ,
        };
        cx.drive(self.y, drive);
    }
}

/// The finding that reading `level` as an input makes, if any.
fn unclear(level: Level) -> Option<FindingKind> {
    match level {
        Level::Low | Level::High => None,
        Level::Floating => Some(FindingKind::FloatingInput),
        Level::Unknown | Level::Conflict => Some(FindingKind::UnknownInput),
    }
}

fn drive_of(bit: Option<bool>) -> Drive {
    match bit {
        Some(true) => Drive::High,
        Some(false) => Drive::Low,
        None => Drive::Unknown,
    }
}

/// Read an input of a gate, reporting a level that is not a plain 0 or 1.
fn input(cx: &TaskCx, net: NetId, by: &'static str) -> Option<bool> {
    let level = cx.level(net);
    if let Some(kind) = unclear(level) {
        cx.report(Finding { kind, net: Some(net), time: cx.now(), by, component: () });
    }
    level.bit()
}

/// Add the component that drives net `i` from `source`, and return it if
/// it is a flip-flop.
fn add_source(
    sim: &mut Sim,
    i: usize,
    source: &Source,
    ids: &[NetId],
    rails: Rails,
) -> Option<Id<Flop>> {
    match *source {
        Source::Oscillator { half, phase } => {
            let mut u = sim.build_component(format!("U{i}"), Some("oscillator")).on(rails);
            let out = u.add_driver(ids[i], Resistances::PLACEHOLDER);
            u.push_pull(out, "OUT");
            u.spawn(move |cx| async move {
                cx.drive(out, Drive::Low);
                cx.delay(Time::from_ns(phase)).await;
                loop {
                    cx.drive(out, Drive::High);
                    cx.delay(Time::from_ns(half)).await;
                    cx.drive(out, Drive::Low);
                    cx.delay(Time::from_ns(half)).await;
                }
            });
        }
        Source::Gate { op, a, b, delay } => {
            let mut u = sim.build_component(format!("U{i}"), Some("gate")).on(rails);
            let out = u.add_driver(ids[i], Resistances::PLACEHOLDER);
            u.push_pull(out, "Y");
            let (a, b) = (ids[a], ids[b]);
            u.spawn(move |cx| async move {
                loop {
                    let inputs = (input(&cx, a, "A"), input(&cx, b, "B"));
                    let y = match inputs {
                        (Some(a), Some(b)) => Some(op.apply(a, b)),
                        _ => None,
                    };
                    cx.drive(out, drive_of(y));
                    first([cx.changed(a), cx.changed(b)]).await;
                    cx.delay(Time::from_ns(delay)).await;
                }
            });
        }
        Source::Flop { clk, d, delay } => {
            let mut u = sim.build_component(format!("U{i}"), Some("flip-flop")).on(rails);
            let q = u.add_driver(ids[i], Resistances::PLACEHOLDER);
            u.push_pull(q, "Q");
            let flop = Flop {
                clk: ids[clk],
                d: ids[d],
                q,
                delay: Time::from_ns(delay),
                clk_was: Level::Floating,
                pending: VecDeque::new(),
                edges: Vec::new(),
            };
            let id = u.add(flop);
            sim.watch(ids[clk], id.device());
            return Some(id);
        }
        Source::Logic { op, a, b } => {
            let mut u = sim.build_component(format!("U{i}"), Some("logic")).on(rails);
            let y = u.add_driver(ids[i], Resistances::PLACEHOLDER);
            u.push_pull(y, "Y");
            let id = u.add(Logic { op, a: ids[a], b: ids[b], y });
            sim.watch(ids[a], id.device());
            sim.watch(ids[b], id.device());
        }
        Source::Buffer { en, a } => {
            let mut u = sim.build_component(format!("U{i}"), Some("buffer")).on(rails);
            let y = u.add_driver(ids[i], Resistances::PLACEHOLDER);
            u.push_pull(y, "Y");
            let id = u.add(Buffer { en: ids[en], a: ids[a], y });
            sim.watch(ids[en], id.device());
            sim.watch(ids[a], id.device());
        }
    }
    None
}

/// Everything a run leaves that can be looked at, with nets and components
/// by name, so that runs of circuits built in different orders compare.
#[derive(Debug, PartialEq, Eq)]
pub struct Outcome {
    /// How the last part of the run ended. A fault lists its components by
    /// name, where the simulation lists them in the order they were added.
    pub result: Result<Stop, Fault>,
    pub now: Time,
    /// For each net, its history and how often it changed.
    pub nets: BTreeMap<String, (Vec<(Time, Level)>, u64)>,
    /// Kind, net, time, what noticed it and component, in the order found.
    pub findings: Vec<(FindingKind, Option<String>, Time, &'static str, String)>,
    /// The rising edges each flip-flop saw, by the index of its net.
    pub flops: BTreeMap<usize, Vec<Time>>,
}

/// A circuit built into a simulation.
pub struct Run {
    pub sim: Sim,
    flops: Vec<(usize, Id<Flop>)>,
    result: Result<Stop, Fault>,
}

impl Run {
    /// Build `circuit`, adding its nets and their components in `order`.
    ///
    /// Net i is "N{i}", its source "U{i}", its pull "R{i}" and the probe
    /// its stimuli come from "TP{i}", whatever the order.
    pub fn new(circuit: &Circuit, order: &[usize]) -> Run {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        sim.allow(FindingKind::FloatingInput);
        sim.allow(FindingKind::UnknownInput);
        sim.allow(FindingKind::Contention);
        let mut ids = vec![None; circuit.nets.len()];
        for &i in order {
            ids[i] = Some(sim.add_net(format!("N{i}")));
        }
        let ids: Vec<NetId> = ids.into_iter().map(|id| id.expect("order has every net")).collect();
        let mut flops = Vec::new();
        let mut probes = BTreeMap::new();
        for &i in order {
            let net = &circuit.nets[i];
            if let Some(source) = &net.source
                && let Some(flop) = add_source(&mut sim, i, source, &ids, rails)
            {
                flops.push((i, flop));
            }
            if let Some(pull) = net.pull {
                let r = sim
                    .build_component(format!("R{i}"), Some("resistor"))
                    .on(rails)
                    .add_driver(ids[i], Resistances::PLACEHOLDER);
                sim.drive(r, pull);
            }
            if circuit.stimuli.iter().any(|stimulus| stimulus.net == i) {
                let tp = sim
                    .build_component(format!("TP{i}"), Some("probe"))
                    .on(rails)
                    .add_driver(ids[i], Resistances::PLACEHOLDER);
                probes.insert(i, tp);
            }
        }
        for stimulus in &circuit.stimuli {
            let sourced = circuit.nets[stimulus.net].source.is_some();
            let drive = match stimulus.drive {
                Drive::Low if sourced && !stimulus.force => Drive::PullDown,
                Drive::High if sourced && !stimulus.force => Drive::PullUp,
                Drive::Unknown if sourced && !stimulus.force => Drive::HighZ,
                drive => drive,
            };
            sim.schedule_drive(probes[&stimulus.net], drive, stimulus.time);
        }
        Run { sim, flops, result: Ok(Stop::Deadline) }
    }

    /// Run until `deadline`, unless an earlier part faulted.
    pub fn until(&mut self, deadline: Time) {
        if self.result.is_ok() {
            self.result = self.sim.run_until(deadline).map_err(by_name);
        }
    }

    pub fn outcome(&self) -> Outcome {
        let nets = self.sim.nets();
        let name = |id| self.sim.component(id).to_string();
        Outcome {
            result: self.result.clone(),
            now: self.sim.now(),
            nets: nets
                .ids()
                .map(|net| {
                    (nets.name(net).to_owned(), (nets.history(net).to_vec(), nets.changes(net)))
                })
                .collect(),
            findings: self
                .sim
                .findings()
                .iter()
                .map(|f| {
                    let net = f.net.map(|net| nets.name(net).to_owned());
                    (f.kind, net, f.time, f.by, name(f.component))
                })
                .collect(),
            flops: self.flops.iter().map(|&(i, id)| (i, self.sim.get(id).edges.clone())).collect(),
        }
    }

    /// The run as VCD.
    pub fn vcd(&self) -> String {
        let mut out = String::new();
        vcd::write_all(&mut out, self.sim.nets(), self.sim.now()).expect("a string takes it");
        out
    }
}

/// `fault` with its components sorted by name.
fn by_name(mut fault: Fault) -> Fault {
    if let Fault::ShortCircuit { components, .. } | Fault::Oscillation { components, .. } =
        &mut fault
    {
        components.sort_by(|a, b| a.reference.cmp(&b.reference));
    }
    fault
}

/// The order the nets of `circuit` are numbered in.
pub fn in_order(circuit: &Circuit) -> Vec<usize> {
    (0..circuit.nets.len()).collect()
}
