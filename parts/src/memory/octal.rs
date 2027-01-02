//! The memory's side of a bus with eight data lines and a data strobe, or twice
//! that.
//!
//! A transfer lasts for as long as the select input is low. The memory takes a
//! byte from the lines at a rising edge of the clock, and at double transfer
//! rate at a falling one too, and drives them and the strobe a while after the
//! edges of a read. At the highest clock that while is longer than half a
//! period, so the outputs have a queue of changes, each of which comes.
//!
//! A flash also has a mode with one line in each direction, the lowest data
//! line in and the next one out, and an open-drain output for errors.

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::pin::In;
use microsim_core::sim::net::{Drive, DriverId, Electricals, Level, NetId};
use microsim_core::sim::task::Signal;
use microsim_core::sim::{Builder, State, TaskCx, Time, first};

use crate::bits::drive;

/// Eight data lines, the lowest first, and their strobe: nets, or their names.
#[derive(Clone, Copy, Debug)]
pub(super) struct Lane<T> {
    pub data: [T; 8],
    pub strobe: T,
}

/// The nets of the bus.
#[derive(Clone, Copy, Debug)]
pub(super) struct Nets {
    /// The select input, active low.
    pub select: NetId,
    pub clock: NetId,
    /// The data lines, the lowest first.
    pub data: [NetId; 8],
    pub strobe: NetId,
    /// The data lines from the ninth on, on a bus that has them.
    pub upper: Option<Lane<NetId>>,
    /// An open-drain output that is low for an error, if the package has it.
    pub error: Option<NetId>,
}

/// What findings name the inputs, and what is checked on them.
#[derive(Clone, Copy, Debug)]
pub(super) struct Labels {
    pub select: &'static str,
    pub clock: &'static str,
    pub data: [&'static str; 8],
    pub strobe: &'static str,
    /// Those of [`Nets::upper`].
    pub upper: Option<Lane<&'static str>>,
    pub select_setup: &'static str,
    pub data_setup: &'static str,
    pub deselect: &'static str,
    pub clock_high: &'static str,
    pub clock_low: &'static str,
    pub clock_period: &'static str,
}

/// What a memory asks of the inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Requirements {
    /// The select input low before the clock rises.
    pub select_setup: Time,
    /// The data lines before the edge that takes them.
    pub data_setup: Time,
    /// The select input high between transfers.
    pub deselect: Time,
    /// The clock high, and low.
    pub clock_pulse: Time,
}

/// The transfer is over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Deselected;

/// An edge of the clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Edge {
    Rose,
    Fell,
}

/// A change of the outputs.
#[derive(Clone, Copy, Debug)]
enum Change {
    /// The byte on the data lines, or levels nobody knows.
    Data(Option<u8>),
    /// The same on the upper ones.
    Upper(Option<u8>),
    /// The level of the data line that is an output with one line in each
    /// direction, or one nobody knows.
    Line(Option<bool>),
    /// Whether the strobe is high, or None for high impedance.
    Strobe(Option<bool>),
    /// The same of the upper one.
    UpperStrobe(bool),
    /// Whether the error output is low.
    Error(bool),
    /// All are at high impedance.
    Release,
}

/// The outputs, whose changes come later.
#[derive(Clone)]
struct Outputs {
    /// The changes to come, the soonest first.
    queue: State<VecDeque<(Time, Change)>>,
    wake: Signal,
}

impl Outputs {
    fn new(sim: &mut Builder, nets: Nets, through: &Electricals) -> Outputs {
        let queue = sim.state(VecDeque::new());
        let wake = sim.signal();
        let data = nets.data.map(|net| sim.driver_add(net, through));
        let strobe = sim.driver_add(nets.strobe, through);
        let error = nets.error.map(|net| sim.driver_add(net, through));
        let mut add = |net| sim.driver_add(net, through);
        let upper = nets
            .upper
            .map(|upper| Lane { data: upper.data.map(&mut add), strobe: add(upper.strobe) });
        let outputs = Outputs { queue, wake };
        let shared = outputs.clone();
        sim.powered_spawn(move |cx| shared.clone().run(cx, Lane { data, strobe }, upper, error));
        outputs
    }

    async fn run(
        mut self,
        cx: TaskCx,
        lower: Lane<DriverId>,
        upper: Option<Lane<DriverId>>,
        error: Option<DriverId>,
    ) {
        self.queue.with(VecDeque::clear);
        let set = |driver: Option<DriverId>, drive| {
            if let Some(driver) = driver {
                cx.drive(driver, drive);
            }
        };
        let show = |data: [DriverId; 8], byte: Option<u8>| {
            for (driver, bit) in data.into_iter().zip(0..) {
                cx.drive(driver, drive(byte.map(|byte| byte >> bit & 1 != 0)));
            }
        };
        loop {
            let woken = self.wake.wait();
            let now = cx.now();
            while let Some((_, change)) =
                self.queue.with(|queue| queue.pop_front_if(|&mut (time, _)| time <= now))
            {
                match change {
                    Change::Data(byte) => show(lower.data, byte),
                    Change::Upper(byte) => show(upper.expect("the bus has them").data, byte),
                    Change::Line(is_high) => cx.drive(lower.data[1], drive(is_high)),
                    Change::Strobe(Some(is_high)) => cx.drive(lower.strobe, drive(Some(is_high))),
                    Change::Strobe(None) => cx.drive(lower.strobe, Drive::HighZ),
                    Change::UpperStrobe(is_high) => {
                        set(upper.map(|upper| upper.strobe), drive(Some(is_high)));
                    }
                    Change::Error(true) => set(error, Drive::Low),
                    Change::Error(false) => set(error, Drive::HighZ),
                    Change::Release => {
                        for Lane { data, strobe } in [Some(lower), upper].into_iter().flatten() {
                            data.into_iter().for_each(|driver| cx.drive(driver, Drive::HighZ));
                            cx.drive(strobe, Drive::HighZ);
                        }
                        set(error, Drive::HighZ);
                    }
                }
            }
            match self.queue.get(|queue| queue.front().map(|&(time, _)| time)) {
                Some(time) => _ = first([woken, cx.until(time)]).await,
                None => woken.await,
            }
        }
    }

    fn push(&mut self, time: Time, change: Change) {
        self.queue.with(|queue| {
            let place = queue.partition_point(|&(other, _)| other <= time);
            queue.insert(place, (time, change));
        });
        self.wake.raise();
    }

    /// Drive nothing from `time` on.
    fn release(&mut self, time: Time) {
        self.queue.with(|queue| queue.retain(|&(other, _)| other < time));
        self.push(time, Change::Release);
    }
}

/// A memory's connection to the bus.
#[derive(Clone)]
pub(super) struct Bus {
    cx: TaskCx,
    select: In,
    clock: In,
    data: [In; 8],
    strobe: In,
    upper: Option<Lane<In>>,
    /// An input that ends a transfer when it is low.
    reset: In,
    outputs: Outputs,
    labels: &'static Labels,
    requirements: Requirements,
    /// From the end of a transfer to the outputs at high impedance.
    disable: Time,
    /// The least period of the clock, from the next rising edge on.
    period: Time,
    /// The level of the clock at its last edge, or when the transfer began.
    clock_was: Level,
    selected_at: Time,
    /// When the clock last rose in this transfer.
    rose_at: Option<Time>,
    /// The rising edges of the clock in this transfer.
    clocks: u64,
    is_over: bool,
}

impl Bus {
    pub fn new(
        sim: &mut Builder,
        nets: Nets,
        reset: In,
        labels: &'static Labels,
        requirements: Requirements,
        disable: Time,
        through: &Electricals,
    ) -> Bus {
        let outputs = Outputs::new(sim, nets, through);
        let upper = nets.upper.zip(labels.upper).map(|(nets, names)| Lane {
            data: std::array::from_fn(|n| In::new(sim, nets.data[n]).named(names.data[n])),
            strobe: In::new(sim, nets.strobe).named(names.strobe),
        });
        Bus {
            cx: sim.cx(),
            select: In::new(sim, nets.select).named(labels.select),
            clock: In::new(sim, nets.clock).named(labels.clock),
            data: std::array::from_fn(|n| In::new(sim, nets.data[n]).named(labels.data[n])),
            strobe: In::new(sim, nets.strobe).named(labels.strobe),
            upper,
            reset,
            outputs,
            labels,
            requirements,
            disable,
            period: Time::ZERO,
            clock_was: Level::Floating,
            selected_at: Time::ZERO,
            rose_at: None,
            clocks: 0,
            is_over: true,
        }
    }

    /// Wait for the select input to fall, or for the reset input to. Returns
    /// whether a transfer begins.
    ///
    /// The clock is held to a period of at least `period`, until
    /// [`Bus::period_set`].
    pub async fn select(&mut self, period: Time) -> bool {
        let mut was = self.select.level();
        loop {
            first([self.select.changed(), self.reset.changed()]).await;
            if self.reset.level() == Level::Low {
                return false;
            }
            let is = self.select.level();
            if is == Level::Low && std::mem::replace(&mut was, is) != Level::Low {
                break;
            }
        }
        let now = self.cx.now();
        if let Some((began, Level::High)) = self.select.previous()
            && now - began < self.requirements.deselect
        {
            self.cx.report(Finding::pulse_duration(self.select.net(), now, self.labels.deselect));
        }
        (self.selected_at, self.rose_at, self.clocks) = (now, None, 0);
        (self.is_over, self.period) = (false, period);
        self.clock_was = self.clock.level();
        true
    }

    /// Hold the clock to a period of at least `period` for the rest of the
    /// transfer.
    pub fn period_set(&mut self, period: Time) {
        self.period = period;
    }

    /// Have the data lines need `time` before the edges that take them.
    pub fn data_setup_set(&mut self, time: Time) {
        self.requirements.data_setup = time;
    }

    /// Have the select input need to be high for `time` until the next
    /// transfer.
    pub fn deselect_set(&mut self, time: Time) {
        self.requirements.deselect = time;
    }

    /// The rising edges of the clock in the last transfer, or so far in this
    /// one.
    pub fn clocks(&self) -> u64 {
        self.clocks
    }

    /// Wait for the next edge of the clock.
    ///
    /// Once the select input is no longer low, the outputs are released and the
    /// transfer is over.
    pub async fn edge(&mut self) -> Result<Edge, Deselected> {
        while !self.is_over {
            let inputs = [self.clock, self.select, self.reset];
            first(inputs.map(In::changed)).await;
            // A select input that floats ends the transfer, and is a finding.
            if self.select.sample() != Some(false) || self.reset.level() == Level::Low {
                self.outputs.release(self.cx.now() + self.disable);
                self.is_over = true;
                break;
            }
            let (was, is) = (self.clock_was, self.clock.level());
            if was == is {
                continue;
            }
            self.clock_was = is;
            let Some(is_high) = self.clock.sample() else { continue };
            self.clock_check(was, is_high);
            return Ok(if is_high { Edge::Rose } else { Edge::Fell });
        }
        Err(Deselected)
    }

    /// Wait for the clock to rise.
    pub async fn rise(&mut self) -> Result<(), Deselected> {
        while self.edge().await? != Edge::Rose {}
        Ok(())
    }

    /// Wait for the clock to fall.
    pub async fn fall(&mut self) -> Result<(), Deselected> {
        while self.edge().await? != Edge::Fell {}
        Ok(())
    }

    /// Let `clocks` rising edges of the clock pass.
    pub async fn skip(&mut self, clocks: u32) -> Result<(), Deselected> {
        for _ in 0..clocks {
            self.rise().await?;
        }
        Ok(())
    }

    /// Let the clocks pass until the transfer is over.
    pub async fn ignore(&mut self) {
        while self.edge().await.is_ok() {}
    }

    /// Check the clock at an edge, after which it `is_high`.
    fn clock_check(&mut self, was: Level, is_high: bool) {
        let now = self.cx.now();
        let net = self.clock.net();
        if let Some((began, _)) = self.clock.previous()
            && was.bit().is_some()
            && now - began < self.requirements.clock_pulse
        {
            let by = if is_high { self.labels.clock_low } else { self.labels.clock_high };
            self.cx.report(Finding::pulse_duration(net, now, by));
        }
        if !is_high {
            return;
        }
        self.clocks += 1;
        match self.rose_at.replace(now) {
            None if now - self.selected_at < self.requirements.select_setup => {
                let select = self.select.net();
                self.cx.report(Finding::setup_time(select, now, self.labels.select_setup));
            }
            Some(before) if now - before < self.period => {
                self.cx.report(Finding::clock_frequency(net, now, self.labels.clock_period));
            }
            _ => {}
        }
    }

    /// `input` as it is now, which has to be steady for its set-up time.
    fn sample(&self, input: In) -> Option<bool> {
        let now = self.cx.now();
        if now - input.changed_at() < self.requirements.data_setup {
            self.cx.report(Finding::setup_time(input.net(), now, self.labels.data_setup));
        }
        input.sample()
    }

    /// The byte on the data lines, unless one of them is not clear.
    pub fn take(&self) -> Option<u8> {
        self.byte(self.data)
    }

    /// The same on the upper ones.
    pub fn upper_take(&self) -> Option<u8> {
        self.byte(self.upper.expect("the bus has them").data)
    }

    fn byte(&self, data: [In; 8]) -> Option<u8> {
        let bits = data.map(|line| self.sample(line));
        bits.iter().rev().try_fold(0, |byte, &bit| Some(byte << 1 | u8::from(bit?)))
    }

    /// The level of the data line that is the input with one line in each
    /// direction, unless it is not clear.
    pub fn line_take(&self) -> Option<bool> {
        self.sample(self.data[0])
    }

    /// The level of the strobe, unless it is not clear.
    pub fn strobe_take(&self) -> Option<bool> {
        self.sample(self.strobe)
    }

    /// The same of the upper one.
    pub fn upper_strobe_take(&self) -> Option<bool> {
        self.sample(self.upper.expect("the bus has it").strobe)
    }

    /// Drive the data lines to `byte`, or to levels nobody knows, `delay` from
    /// now.
    pub fn drive(&mut self, byte: Option<u8>, delay: Time) {
        self.outputs.push(self.cx.now() + delay, Change::Data(byte));
    }

    /// The same of the upper ones.
    pub fn upper_drive(&mut self, byte: Option<u8>, delay: Time) {
        self.outputs.push(self.cx.now() + delay, Change::Upper(byte));
    }

    /// Drive the data line that is the output with one line in each direction,
    /// or have it at a level nobody knows, `delay` from now.
    pub fn line_drive(&mut self, is_high: Option<bool>, delay: Time) {
        self.outputs.push(self.cx.now() + delay, Change::Line(is_high));
    }

    /// Have the error output be low or at high impedance, `delay` from now.
    pub fn error(&mut self, is_low: bool, delay: Time) {
        self.outputs.push(self.cx.now() + delay, Change::Error(is_low));
    }

    /// Drive the strobe, `delay` from now.
    pub fn strobe(&mut self, is_high: bool, delay: Time) {
        self.outputs.push(self.cx.now() + delay, Change::Strobe(Some(is_high)));
    }

    /// The same of the upper one.
    pub fn upper_strobe(&mut self, is_high: bool, delay: Time) {
        self.outputs.push(self.cx.now() + delay, Change::UpperStrobe(is_high));
    }

    /// Have the strobe be at high impedance, `delay` from now.
    pub fn strobe_release(&mut self, delay: Time) {
        self.outputs.push(self.cx.now() + delay, Change::Strobe(None));
    }

    /// Whether the clock was high at its last edge, or when the transfer began
    /// if it had none.
    pub fn is_clock_high(&self) -> bool {
        self.clock_was == Level::High
    }
}

/// Report a `select` input that stays low for longer than `longest`, as `by`.
pub(super) async fn select_watch(cx: TaskCx, select: In, longest: Time, by: &'static str) {
    loop {
        select.falling().await;
        first([select.changed(), cx.delay(longest + Time::from_ps(1))]).await;
        if select.level() == Level::Low {
            cx.report(Finding::protocol(select.net(), cx.now(), by));
        }
    }
}
