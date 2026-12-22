//! The 1-Wire bus, as a part on it sees it.
//!
//! Written from Maxim's DS18B20 data sheet, 19-7487 rev 6, sections 1-Wire
//! Bus System and 1-Wire Signaling, and from application note 187, "1-Wire
//! Search Algorithm", for Search ROM. Only standard speed is modelled.
//!
//! The controller starts everything by pulling DQ low. A low of tRSTL or
//! more is a reset, which every target answers with a presence pulse.
//! Shorter lows are time slots of one bit each, least significant bit
//! first. A target takes a bit by sampling DQ in a window after the slot
//! starts, and sends a 0 by holding DQ low over the start of the slot.
//!
//! After a reset comes a ROM command, which selects the targets that take
//! the function command after it. [`Target::select`] follows the ROM
//! commands. The part takes the function command and what follows with
//! [`Target::receive`] and [`Target::send`].
//!
//! # What the data sheet gives as a range
//!
//! A target's own timing is a range, and which value a given target has
//! nobody knows. DQ is driven unknown wherever the range leaves it open:
//!
//! - the presence pulse starts tPDHIGH, 15 µs to 60 µs, after the reset and
//!   lasts tPDLOW, 60 µs to 240 µs, so it is surely low from 60 µs to 75 µs
//!   only;
//! - a 0 sent is valid for tRDV, 15 µs, from the start of the slot, and DQ is
//!   let go by the end of the shortest slot, tSLOT of 60 µs.
//!
//! A target samples a bit in a window from 15 µs to 60 µs after the slot
//! starts. A bit whose level changes in the window, or is not 0 or 1, is a
//! finding, and stops the run with [`ComponentFault::Undefined`], as the target
//! could take it either way.
//!
//! # Findings
//!
//! While a target takes part in a transaction, it checks the controller's
//! timing: tRSTH after a reset, tSLOT and tREC between slots, the low time
//! of a slot, and lows too long for a slot and too short for a reset.

use std::ops::Bound;

use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electricals, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time};
use microsim_core::{ComponentFault, Finding};

/// The ROM commands (DS18B20 section ROM Commands).
const SEARCH_ROM: u8 = 0xF0;
const READ_ROM: u8 = 0x33;
const MATCH_ROM: u8 = 0x55;
const SKIP_ROM: u8 = 0xCC;
const ALARM_SEARCH: u8 = 0xEC;

/// The 1-Wire CRC of `bytes`, taken least significant bit first.
///
/// The polynomial is X⁸ + X⁵ + X⁴ + 1, from a shift register cleared to 0
/// (DS18B20 section CRC Generation, application note 27).
pub fn crc(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in bytes {
        let mut byte = byte;
        for _ in 0..8 {
            let feedback = (crc ^ byte) & 1;
            crc >>= 1;
            if feedback != 0 {
                crc ^= 0x8C;
            }
            byte >>= 1;
        }
    }
    crc
}

/// A 64-bit ROM code from a family code and a serial number, least
/// significant byte first.
///
/// The last byte is the CRC of the others (DS18B20 figure 8).
pub fn rom(family: u8, serial: [u8; 6]) -> [u8; 8] {
    let mut rom = [0; 8];
    rom[0] = family;
    rom[1..7].copy_from_slice(&serial);
    rom[7] = crc(&rom[..7]);
    rom
}

/// A target's timing, and the controller's timing it requires, at standard
/// speed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPDHIGH, from the end of a reset to the presence pulse.
    pub presence_wait: [Time; 2],
    /// tPDLOW, the presence pulse.
    pub presence_low: [Time; 2],
    /// tRDV, for which a 0 sent is valid from the start of the slot.
    pub read_valid: Time,
    /// When the target samples a bit, from the start of the slot.
    pub sample: [Time; 2],
    /// tSLOT at its shortest.
    pub slot: Time,
    /// tREC, the shortest high between slots.
    pub recovery: Time,
    /// tLOW1 at its shortest, the shortest low that starts a slot.
    pub low_min: Time,
    /// tLOW0 at its longest, the longest low of a slot.
    pub low_max: Time,
    /// tRSTL, the shortest reset.
    pub reset_low: Time,
    /// tRSTH, from the end of a reset to the first slot.
    pub reset_high: Time,
}

impl Timing {
    /// Standard speed.
    ///
    /// As the DS18B20 data sheet gives it in AC Electrical Characteristics
    /// and 1-Wire Signaling.
    pub const STANDARD_SPEED: Timing = Timing {
        presence_wait: [Time::from_us(15), Time::from_us(60)],
        presence_low: [Time::from_us(60), Time::from_us(240)],
        read_valid: Time::from_us(15),
        sample: [Time::from_us(15), Time::from_us(60)],
        slot: Time::from_us(60),
        recovery: Time::from_us(1),
        low_min: Time::from_us(1),
        low_max: Time::from_us(120),
        reset_low: Time::from_us(480),
        reset_high: Time::from_us(480),
    };
}

/// How a target names DQ and its timing limits in findings.
///
/// Such as "tRSTH, reset to the first slot".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Labels {
    pub dq: &'static str,
    pub reset_high: &'static str,
    pub slot: &'static str,
    pub recovery: &'static str,
    pub low_min: &'static str,
    /// A low that ends in the sampling window.
    pub write_low: &'static str,
    /// A low too long for a slot and too short for a reset.
    pub reset_low: &'static str,
}

/// A reset ended what the target was doing.
///
/// The target has answered it with its presence pulse, and
/// [`Target::select`] follows the ROM command next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reset;

/// What a target does in a slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    /// Nothing: it waits for a reset.
    None,
    /// Send a bit, or one nobody knows.
    Send(Option<bool>),
    /// Send whether an operation that ends at the time is over.
    Done(Time),
    Receive,
}

/// What the ROM command left the target to do.
enum Rom {
    Selected,
    /// Wait for a reset.
    Deselected,
    /// Wait for a reset, which must come next.
    Searched,
}

/// A part's connection to the bus.
///
/// Its methods are for use inside the part's task.
#[derive(Clone)]
pub struct Target {
    cx: TaskCx,
    dq: In,
    out: Out,
    rom: [u8; 8],
    timing: Timing,
    labels: &'static Labels,
    /// A reset that the target answered, whose ROM command is still to
    /// come.
    reset: bool,
    /// When the reset the target last answered ended, until a slot starts.
    presence: Option<Time>,
    /// When the last slot the target took part in started and ended.
    fell: Option<Time>,
    rose: Option<Time>,
}

impl Target {
    /// Connect a part with ROM code `rom` to the bus on `dq`.
    ///
    /// It drives nothing until it answers a reset.
    pub fn new(
        sim: &mut Builder,
        dq: NetId,
        rom: [u8; 8],
        timing: Timing,
        labels: &'static Labels,
        electricals: impl Into<Electricals>,
    ) -> Target {
        Target {
            cx: sim.cx(),
            dq: In::new(sim, dq).named(labels.dq),
            out: Out::new(sim, dq, electricals),
            rom,
            timing,
            labels,
            reset: false,
            presence: None,
            fell: None,
            rose: None,
        }
    }

    /// Follow resets and ROM commands until one selects the part for a
    /// function command.
    ///
    /// `alarm` says whether the part answers Alarm Search.
    pub async fn select(&mut self, alarm: impl Fn() -> bool) {
        loop {
            if !self.reset {
                self.idle().await;
            }
            self.reset = false;
            match self.rom_command(&alarm).await {
                Ok(Rom::Selected) => return,
                Ok(Rom::Searched) => self.searched().await,
                Ok(Rom::Deselected) | Err(Reset) => {}
            }
        }
    }

    /// Wait for a reset, and answer it.
    pub async fn idle(&mut self) {
        while self.slot(Part::None).await.is_ok() {}
    }

    /// Wait for a reset that must come next.
    ///
    /// A slot before it stops the run with `fault`.
    pub async fn expect_reset(&mut self, fault: ComponentFault) {
        if self.slot(Part::None).await.is_ok() {
            self.cx.fault(fault);
            self.idle().await;
        }
    }

    /// Take a byte from the controller, least significant bit first.
    pub async fn receive(&mut self) -> Result<u8, Reset> {
        let mut byte = 0;
        for bit in 0..8 {
            byte |= u8::from(self.receive_bit().await?) << bit;
        }
        Ok(byte)
    }

    /// Send a byte to the controller, least significant bit first.
    pub async fn send(&mut self, byte: u8) -> Result<(), Reset> {
        self.transmit(byte, 0).await
    }

    /// Send a byte whose bits set in `unknown` are bits nobody knows.
    ///
    /// The target drives DQ unknown through those bits' slots.
    pub async fn transmit(&mut self, byte: u8, unknown: u8) -> Result<(), Reset> {
        for bit in 0..8 {
            let level = (unknown >> bit & 1 == 0).then_some(byte >> bit & 1 != 0);
            self.slot(Part::Send(level)).await?;
        }
        Ok(())
    }

    /// Send whether an operation that ends at `done` is over.
    ///
    /// The target sends 0 in a slot that starts before `done` and 1 in one
    /// that starts at or after it. Returns which.
    pub async fn send_done(&mut self, done: Time) -> Result<bool, Reset> {
        self.slot(Part::Done(done)).await
    }

    pub async fn receive_bit(&mut self) -> Result<bool, Reset> {
        self.slot(Part::Receive).await
    }

    pub async fn send_bit(&mut self, bit: bool) -> Result<(), Reset> {
        self.slot(Part::Send(Some(bit))).await.map(|_| ())
    }

    /// A ROM command and what follows it, up to a function command.
    async fn rom_command(&mut self, alarm: &impl Fn() -> bool) -> Result<Rom, Reset> {
        match self.receive().await? {
            READ_ROM => {
                for byte in self.rom {
                    self.send(byte).await?;
                }
                Ok(Rom::Selected)
            }
            MATCH_ROM => {
                let mut matches = true;
                for byte in self.rom {
                    matches &= self.receive().await? == byte;
                }
                Ok(if matches { Rom::Selected } else { Rom::Deselected })
            }
            SKIP_ROM => Ok(Rom::Selected),
            SEARCH_ROM => self.search().await,
            ALARM_SEARCH if alarm() => self.search().await,
            ALARM_SEARCH => Ok(Rom::Deselected),
            _ => {
                self.cx.fault(ComponentFault::Undefined {
                    what: "a 1-Wire ROM command the target does not have",
                });
                Ok(Rom::Deselected)
            }
        }
    }

    /// Search ROM: send each bit of the ROM code and its complement, and
    /// leave if the controller chooses the other.
    ///
    /// Application note 187, table 2.
    async fn search(&mut self) -> Result<Rom, Reset> {
        for index in 0..64 {
            let bit = self.rom[index / 8] >> (index % 8) & 1 != 0;
            self.send_bit(bit).await?;
            self.send_bit(!bit).await?;
            if self.receive_bit().await? != bit {
                return Ok(Rom::Deselected);
            }
        }
        Ok(Rom::Searched)
    }

    /// Wait for the reset that must follow a search the target came
    /// through.
    ///
    /// The DS18B20 data sheet says the controller "must return to Step 1
    /// (Initialization)" after every Search ROM cycle (section Search ROM),
    /// but its figure 13 has the function command follow. A slot
    /// stops the run.
    async fn searched(&mut self) {
        self.expect_reset(ComponentFault::Undefined {
            what: "a 1-Wire slot after Search ROM without a reset, which the DS18B20 data \
                   sheet forbids and its figure 13 allows",
        })
        .await;
    }

    /// One time slot, from the controller pulling DQ low to DQ high again.
    ///
    /// Returns the bit taken, or the bit sent.
    async fn slot(&mut self, part: Part) -> Result<bool, Reset> {
        self.dq.falling().await;
        let fell = self.cx.now();
        if part != Part::None {
            self.check_start(fell);
            self.fell = Some(fell);
        }
        let t = self.timing;
        let part = match part {
            Part::Done(done) => Part::Send(Some(fell >= done)),
            part => part,
        };
        let bit = match part {
            Part::None | Part::Done(_) => false,
            Part::Send(None) => {
                self.out.drive(Drive::Unknown);
                self.cx.until(fell + t.slot).await;
                self.out.drive(Drive::HighZ);
                false
            }
            Part::Send(Some(false)) => {
                self.out.drive(Drive::Low);
                self.cx.delay(t.read_valid).await;
                self.out.drive(Drive::Unknown);
                self.cx.until(fell + t.slot).await;
                self.out.drive(Drive::HighZ);
                false
            }
            Part::Send(Some(true)) => true,
            Part::Receive => {
                self.cx.until(fell + t.sample[1]).await;
                self.sample(fell)
            }
        };
        let rose = if self.dq.level() == Level::High {
            self.dq.changed_at()
        } else {
            self.dq.rising().await;
            self.cx.now()
        };
        let low = rose - fell;
        if low >= t.reset_low {
            self.answer(rose).await;
            self.reset = true;
            return Err(Reset);
        }
        if part != Part::None {
            self.rose = Some(rose);
            self.check_low(fell, low);
        }
        Ok(bit)
    }

    /// The bit on DQ through the sampling window of a slot that started at
    /// `fell`.
    fn sample(&self, fell: Time) -> bool {
        let net = self.dq.net();
        let [from, to] = self.timing.sample.map(|time| fell + time);
        let (level, changes) = self.cx.nets(|nets| {
            let between = (Bound::Excluded(from), Bound::Excluded(to));
            let changes = nets.changes_in(net, between).next().is_some();
            (nets.level_at(net, from), changes)
        });
        let finding = if changes {
            Some(Finding::pulse_duration(net, from, self.labels.write_low))
        } else {
            Finding::unclear_input(level, net, from, self.labels.dq)
        };
        if let Some(finding) = finding {
            self.cx.report(finding);
            self.cx.fault(ComponentFault::Undefined {
                what: "a 1-Wire bit the target could take either way",
            });
        }
        level == Level::High
    }

    /// Check the controller's timing at the start of a slot.
    fn check_start(&mut self, fell: Time) {
        let t = self.timing;
        let net = self.dq.net();
        if let Some(presence) = self.presence.take() {
            if fell - presence < t.reset_high {
                self.cx.report(Finding::pulse_duration(net, fell, self.labels.reset_high));
            }
        } else if let Some(last) = self.fell
            && fell - last < t.slot + t.recovery
        {
            self.cx.report(Finding::pulse_duration(net, fell, self.labels.slot));
        }
        if let Some(rose) = self.rose
            && fell - rose < t.recovery
        {
            self.cx.report(Finding::pulse_duration(net, fell, self.labels.recovery));
        }
    }

    /// Check the low of a slot that started at `fell`.
    fn check_low(&self, fell: Time, low: Time) {
        let net = self.dq.net();
        if low < self.timing.low_min {
            self.cx.report(Finding::pulse_duration(net, fell, self.labels.low_min));
        } else if low > self.timing.low_max {
            self.cx.report(Finding::pulse_duration(net, fell + low, self.labels.reset_low));
            self.cx.fault(ComponentFault::Undefined {
                what: "a 1-Wire low too long for a slot and too short for a reset",
            });
        }
    }

    /// Answer a reset that ended at `rose` with a presence pulse.
    ///
    /// DQ is driven unknown where tPDHIGH and tPDLOW leave it open.
    async fn answer(&mut self, rose: Time) {
        let t = self.timing;
        let changes = [
            (t.presence_wait[0], Drive::Unknown),
            (t.presence_wait[1], Drive::Low),
            (t.presence_wait[0] + t.presence_low[0], Drive::Unknown),
            (t.presence_wait[1] + t.presence_low[1], Drive::HighZ),
        ];
        for (after, drive) in changes {
            self.cx.until(rose + after).await;
            self.out.drive(drive);
        }
        self.presence = Some(rose);
        self.fell = None;
        self.rose = None;
    }
}

pub mod testing;

#[cfg(test)]
mod tests;
