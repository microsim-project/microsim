//! The target side of an SPI bus: what a part does to take part in its
//! transfers.
//!
//! SPI has no specification of its own, so each part's datasheet decides.
//! What they share is this. A transfer starts when the part's /CS falls
//! and ends when it rises. The part takes bits from DI on the rising edges
//! of CLK and shifts its own out on DO on the falling edges, the most
//! significant bit first. SPI modes 0 and 3 both work that way. DO is at
//! high impedance while /CS is high.
//!
//! [`Target`] follows the bus and checks its timing. A part's task awaits
//! its methods: [`Target::select`] for a transfer to begin, then
//! [`Target::receive`] and [`Target::send`] for its bytes. /CS rising in
//! the middle of one ends it with [`Deselected`]. A part whose byte
//! depends on when it is loaded sends it with [`Target::transmit_loaded`].
//!
//! # Timing
//!
//! DO follows the falling edge of CLK by the part's output delay, and is
//! released after /CS rises by its disable time. Of what a part asks of
//! its inputs, [`Requirements`] has what is checked. What misses it is a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) or
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding, and the
//! target carries on as if it had been met.
//!
//! Not checked: the set-up and hold times of /CS relative to CLK, and the
//! hold time of DI.
//!
//! # Four data lines
//!
//! Some parts can use four data lines in parts of a transfer: DI and DO
//! become IO0 and IO1, and two more pins IO2 and IO3. A target made with
//! [`Target::with_four_lines`] takes and sends four bits per clock, IO3
//! the highest, with [`Target::receive_quad`] and [`Target::send_quad`].
//! The timing is that of DI and DO.

use microsim_core::Finding;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electricals, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};

/// The nets of the bus, by the part's names for its pins.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// /CS, active low.
    pub cs: NetId,
    pub clk: NetId,
    /// DI, the part's data input.
    pub di: NetId,
    /// DO, the part's data output.
    pub r#do: NetId,
}

/// /CS rose, or stopped being a plain low, before a byte was over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Deselected;

/// The output delays of a part, and what it asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From CLK falling to DO valid, such as tCLQV.
    pub output_valid: Time,
    /// From /CS rising to DO at high impedance, such as tSHQZ.
    pub disable: Time,
    pub requirements: Requirements,
}

/// What is checked on the inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    pub clock: Clock,
    /// DI before CLK rises, such as tDVCH.
    pub data_setup: Time,
    /// /CS high between transfers, such as tSHSL.
    pub deselect: Time,
}

/// The shortest high and low times of CLK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    pub high: Time,
    pub low: Time,
}

/// What the findings of a target name its inputs and requirements, such
/// as "CLK" and "CLK high".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Labels {
    pub cs: &'static str,
    pub clk: &'static str,
    pub di: &'static str,
    pub clock: ClockLabels,
    pub data_setup: &'static str,
    pub deselect: &'static str,
}

/// What the findings of a target with four data lines name them, IO0 to
/// IO3, and their set-up time, such as "IO before CLK↑".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QuadLabels {
    pub io: [&'static str; 4],
    pub data_setup: &'static str,
}

/// What the findings of a target name the high and low times of CLK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClockLabels {
    pub high: &'static str,
    pub low: &'static str,
}

const NO_QUAD: &str = "the target has four data lines";

/// An edge of CLK.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Edge {
    Rose,
    Fell,
}

/// A part's connection to the bus. Its methods are for use inside the
/// part's task.
#[derive(Clone)]
pub struct Target {
    cx: TaskCx,
    cs: In,
    clk: In,
    di: In,
    out: Out,
    quad: Option<Quad>,
    pins: Pins,
    timing: Timing,
    labels: &'static Labels,
    /// What the part drives its outputs through.
    electricals: Electricals,
    /// What CLK is held to in the transfer in progress.
    clock: (Clock, &'static ClockLabels),
    /// The level of CLK at its last edge, or when the part was selected.
    clk_was: Level,
    selected_at: Time,
}

/// What a target with four data lines has besides DI and DO.
#[derive(Clone)]
struct Quad {
    /// IO0 to IO3 as inputs.
    inputs: [In; 4],
    /// IO0, IO2 and IO3 as outputs. IO1 is DO.
    outputs: [Out; 3],
    data_setup: &'static str,
}

impl Target {
    /// Connect a part to the bus. It drives nothing until it sends.
    pub fn new(
        sim: &mut Builder,
        pins: Pins,
        timing: Timing,
        labels: &'static Labels,
        electricals: impl Into<Electricals>,
    ) -> Target {
        let electricals = electricals.into();
        Target {
            cx: sim.cx(),
            cs: In::new(sim, pins.cs).named(labels.cs),
            clk: In::new(sim, pins.clk).named(labels.clk),
            di: In::new(sim, pins.di).named(labels.di),
            out: Out::delayed(sim, pins.r#do, timing.output_valid, &electricals),
            quad: None,
            pins,
            timing,
            labels,
            electricals,
            clock: (timing.requirements.clock, &labels.clock),
            clk_was: Level::Floating,
            selected_at: Time::ZERO,
        }
    }

    /// Give the target four data lines: DI and DO as IO0 and IO1, and
    /// IO2 and IO3 on the nets given.
    pub fn with_four_lines(
        mut self,
        sim: &mut Builder,
        io2: NetId,
        io3: NetId,
        labels: &'static QuadLabels,
    ) -> Target {
        let nets = [self.pins.di, self.pins.r#do, io2, io3];
        let delay = self.timing.output_valid;
        self.quad = Some(Quad {
            inputs: [0, 1, 2, 3].map(|io| In::new(sim, nets[io]).named(labels.io[io])),
            outputs: [nets[0], io2, io3]
                .map(|net| Out::delayed(sim, net, delay, &self.electricals)),
            data_setup: labels.data_setup,
        });
        self
    }

    /// Wait for /CS to fall: the start of a transfer.
    ///
    /// /CS has to fall, so a part is not selected by a /CS that is low
    /// from the start.
    pub async fn select(&mut self) {
        self.cs.falling().await;
        let now = self.cx.now();
        if let Some((began, Level::High)) = self.cs.previous()
            && now - began < self.timing.requirements.deselect
        {
            self.cx.report(Finding::pulse_duration(self.cs.net(), now, self.labels.deselect));
        }
        self.clk_was = self.clk.level();
        self.selected_at = now;
        self.clock = (self.timing.requirements.clock, &self.labels.clock);
    }

    /// Hold CLK to `clock` instead, with findings named by `labels`, until
    /// /CS rises.
    ///
    /// For parts that take a slower clock in some of their transfers, from
    /// the next edge on.
    pub fn retime(&mut self, clock: Clock, labels: &'static ClockLabels) {
        self.clock = (clock, labels);
    }

    /// Take a byte from DI, most significant bit first. Returns at the
    /// rising edge of its last bit.
    pub async fn receive(&mut self) -> Result<u8, Deselected> {
        let mut byte = 0;
        for _ in 0..8 {
            while self.edge().await? != Edge::Rose {}
            let now = self.cx.now();
            if now - self.di.changed_at() < self.timing.requirements.data_setup {
                self.cx.report(Finding::setup_time(self.di.net(), now, self.labels.data_setup));
            }
            byte = byte << 1 | u8::from(self.di.is_high());
        }
        Ok(byte)
    }

    /// Shift a byte out on DO, most significant bit first, each bit from a
    /// falling edge of CLK. Returns when the last bit is on its way.
    pub async fn send(&mut self, byte: u8) -> Result<(), Deselected> {
        self.transmit(byte, 0).await
    }

    /// Shift a byte out as [`Target::send`] does, and drive the bits set
    /// in `unknown` to a level nobody knows.
    pub async fn transmit(&mut self, byte: u8, unknown: u8) -> Result<(), Deselected> {
        for bit in (0..8).rev() {
            while self.edge().await? != Edge::Fell {}
            self.shift(byte, unknown, bit);
        }
        Ok(())
    }

    /// Shift a byte out as [`Target::transmit`] does, loaded only at the
    /// falling edge of CLK that shifts out its first bit.
    ///
    /// `load` gives the byte, the bits of it nobody knows, and what the
    /// part does once the controller has taken the first bit, which
    /// `taken` does at the next rising edge. A controller in SPI mode 0
    /// lets CLK fall after the last bit it wants, and so has a part load a
    /// byte it never takes.
    pub async fn transmit_loaded<T>(
        &mut self,
        load: impl FnOnce() -> (u8, u8, T),
        taken: impl FnOnce(T),
    ) -> Result<(), Deselected> {
        while self.edge().await? != Edge::Fell {}
        let (byte, unknown, then) = load();
        self.shift(byte, unknown, 7);
        while self.edge().await? != Edge::Rose {}
        taken(then);
        for bit in (0..7).rev() {
            while self.edge().await? != Edge::Fell {}
            self.shift(byte, unknown, bit);
        }
        Ok(())
    }

    /// Drive one bit of a byte on DO, after the output delay.
    fn shift(&mut self, byte: u8, unknown: u8, bit: u32) {
        if unknown >> bit & 1 != 0 {
            self.out.drive(Drive::Unknown);
        } else {
            self.out.set(byte >> bit & 1 != 0);
        }
    }

    /// Take a byte from IO3 to IO0, four bits per clock, the high four
    /// first. Returns at the rising edge of the second clock.
    ///
    /// # Panics
    ///
    /// If the target has no four data lines, as for the other methods for
    /// them.
    pub async fn receive_quad(&mut self) -> Result<u8, Deselected> {
        let mut byte = 0;
        for _ in 0..2 {
            while self.edge().await? != Edge::Rose {}
            let now = self.cx.now();
            let quad = self.quad.as_ref().expect(NO_QUAD);
            for input in quad.inputs.iter().rev() {
                if now - input.changed_at() < self.timing.requirements.data_setup {
                    self.cx.report(Finding::setup_time(input.net(), now, quad.data_setup));
                }
                byte = byte << 1 | u8::from(input.is_high());
            }
        }
        Ok(byte)
    }

    /// Shift a byte out on IO3 to IO0, four bits per clock, the high four
    /// first, each four from a falling edge of CLK.
    pub async fn send_quad(&mut self, byte: u8) -> Result<(), Deselected> {
        for four in [byte >> 4, byte & 0xF] {
            while self.edge().await? != Edge::Fell {}
            let bit = |io: u32| if four >> io & 1 != 0 { Drive::High } else { Drive::Low };
            self.drive_quad([bit(0), bit(1), bit(2), bit(3)]);
        }
        Ok(())
    }

    /// From the next falling edge of CLK, drive IO0 to IO3 to a level
    /// nobody knows.
    pub async fn send_quad_unknown(&mut self) -> Result<(), Deselected> {
        while self.edge().await? != Edge::Fell {}
        self.drive_quad([Drive::Unknown; 4]);
        Ok(())
    }

    /// Drive IO0 to IO3, after the output delay.
    fn drive_quad(&mut self, drives: [Drive; 4]) {
        let quad = self.quad.as_mut().expect(NO_QUAD);
        let [io0, io1, io2, io3] = drives;
        self.out.drive(io1);
        for (output, drive) in quad.outputs.iter_mut().zip([io0, io2, io3]) {
            output.drive(drive);
        }
    }

    /// Let `clocks` rising edges of CLK pass, as for the dummy clocks of
    /// a read.
    pub async fn skip(&mut self, clocks: u32) -> Result<(), Deselected> {
        for _ in 0..clocks {
            while self.edge().await? != Edge::Rose {}
        }
        Ok(())
    }

    /// Let the clocks pass until /CS rises.
    pub async fn ignore(&mut self) -> Deselected {
        loop {
            if let Err(deselected) = self.edge().await {
                return deselected;
            }
        }
    }

    /// Wait for the next edge of CLK.
    ///
    /// Once /CS is no longer low, the outputs are released and the transfer
    /// is over.
    async fn edge(&mut self) -> Result<Edge, Deselected> {
        loop {
            first([self.clk.changed(), self.cs.changed()]).await;
            // A /CS that floats deselects the part, and is a finding.
            if self.cs.sample() != Some(false) {
                self.out.drive_after(Drive::HighZ, self.timing.disable);
                for output in self.quad.iter_mut().flat_map(|quad| &mut quad.outputs) {
                    output.drive_after(Drive::HighZ, self.timing.disable);
                }
                return Err(Deselected);
            }
            let (was, is) = (self.clk_was, self.clk.level());
            if was == is {
                continue;
            }
            self.clk_was = is;
            let Some(high) = self.clk.sample() else { continue };
            self.check_pulse(was);
            return Ok(if high { Edge::Rose } else { Edge::Fell });
        }
    }

    /// Report the high or low time of CLK that just ended, if it began
    /// within this transfer and was too short.
    fn check_pulse(&self, was: Level) {
        let Some((began, _)) = self.clk.previous() else { return };
        let (clock, labels) = self.clock;
        let (minimum, by) = match was {
            Level::High => (clock.high, labels.high),
            Level::Low => (clock.low, labels.low),
            Level::Floating | Level::Unknown | Level::Conflict => return,
        };
        let now = self.cx.now();
        if began >= self.selected_at && now - began < minimum {
            self.cx.report(Finding::pulse_duration(self.clk.net(), now, by));
        }
    }
}

pub mod testing;

#[cfg(test)]
mod tests;
