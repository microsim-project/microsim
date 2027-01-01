//! SAADC, the analog-to-digital converter.
//!
//! 4413_417 v1.11 section 6.23. A SAMPLE converts every channel that has a
//! positive input, in the order of their numbers, and EasyDMA puts the results
//! into the buffer that the last START prepared.
//!
//! A result is the nearest one to the formula of section 6.23.3, within what
//! the resolution has. The converter is ideal otherwise, before it is
//! calibrated too. It takes the voltage of a pin's net as its acquisition time
//! ends, whatever the resistance of its source. A floating pin, or one at a
//! voltage that nobody knows, is a finding and converts to 0.
//!
//! VDD and VDDH are one net, so that VDDHDIV5 is a fifth of VDD.
//!
//! # Timing
//!
//! A conversion takes its acquisition time and [`CONVERSION`], those of a scan
//! follow each other without a gap, and all that goes with the end of one
//! happens at once. STARTED comes [`STARTING`] after a START, and a calibration
//! takes [`CALIBRATION`]. No document has these times. They are those of an
//! nRF52840-QIAA-D with 12 bits and an acquisition time of 3 µs, where END came
//! an eighth of a microsecond after the last DONE. A STOP takes no time.
//!
//! Section 6.23 does not say that a STOP ends the buffer. nrfx has "If there
//! was ongoing conversion the STOP task also triggers the END event", also for
//! one that START only prepared, so that it does here.
//!
//! # What is a finding
//!
//! What no document says, as that nRF52840-QIAA-D does it:
//!
//! - a SAMPLE during a conversion, also one by the internal timer, is ignored
//! - a SAMPLE before the first START converts, gives DONE and RESULTDONE, and
//!   the result is lost
//!
//! # Errata
//!
//! 4413_679 v1.4 has a sequence with registers that the specification leaves
//! out, for errata 212, 241 and 276. It turns the SAADC off and on, which
//! resets it, and puts back three registers whose meaning is not public. Those
//! read as 0 here, and only what they read as can be written to them.
//!
//! Erratum 212, section 3.35: "SAADC stops working" when a scan is followed by
//! conversions of one channel with BURST or an acquisition time below 10 µs. So
//! such a conversion is a fault until firmware has gone through the sequence.
//!
//! # What is a fault
//!
//! What has no model: the resistor ladder, RESP and RESN.
//!
//! What the document does not define or allow:
//!
//! - a SAMPLE between START and STARTED, after the END or the STOP of a buffer,
//!   during a calibration, or without a channel
//! - a START before the last buffer is full, and one of a buffer without room
//! - a scan that does not fit in the rest of the buffer
//! - calibrating between START and END (errata 237 and 252)
//! - changing how the channels convert between START and END
//! - the internal timer with more than one channel, or with a CC below 80
//! - averaging over several channels, which OVERSAMPLE without BURST does
//! - VDDHDIV5 with an acquisition time below 10 µs
//! - disabling the SAADC between START and END, or as it calibrates
//! - converting an input that an enabled comparator has

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::join;
use microsim_core::sim::net::{Level, NetId, Rails};

use crate::Shared;
use crate::easydma::{Buffer, Channel as Dma};
use crate::interface::{self, Block, Io, Model, Refused};
use crate::nvmc::Area;

const START: u32 = 0x000;
const SAMPLE: u32 = 0x004;
const STOP: u32 = 0x008;
const CALIBRATEOFFSET: u32 = 0x00C;
const STARTED: u32 = 0x100;
const END: u32 = 0x104;
const DONE: u32 = 0x108;
const RESULTDONE: u32 = 0x10C;
const CALIBRATEDONE: u32 = 0x110;
const STOPPED: u32 = 0x114;
const LIMITH: u32 = 0x118;
const LIMITL: u32 = 0x11C;
const STATUS: u32 = 0x400;
const ENABLE: u32 = 0x500;
const CH: u32 = 0x510;
const CH_END: u32 = CH + 16 * CHANNELS as u32;
const RESOLUTION: u32 = 0x5F0;
const OVERSAMPLE: u32 = 0x5F4;
const SAMPLERATE: u32 = 0x5F8;
const RESULT: u32 = 0x62C;
const RESULT_END: u32 = RESULT + 12;

/// The registers of the sequence for the errata.
const HIDDEN: [u32; 3] = [0x640, 0x644, 0x648];
const POWER: u32 = 0xFFC;

const CHANNELS: usize = 8;

/// The pins of AIN0 to AIN7 (section 7.1).
pub(crate) const INPUTS: [&str; 8] =
    ["P0.02", "P0.03", "P0.04", "P0.05", "P0.28", "P0.29", "P0.30", "P0.31"];

/// PSELP and PSELN: AIN0 is 1.
const VDD: u32 = 9;
const VDDHDIV5: u32 = 0xD;

// CONFIG.
const LADDERS: u32 = 0x33;
const GAIN: u32 = 8;
const REFSEL: u32 = 1 << 12;
const TACQ: u32 = 16;
const MODE: u32 = 1 << 20;
const BURST: u32 = 1 << 24;
const CONFIG_BITS: u32 = LADDERS | 7 << GAIN | REFSEL | 7 << TACQ | MODE | BURST;

/// MODE of SAMPLERATE: the internal timer.
const TIMERS: u32 = 1 << 12;
const CC: u32 = 0x7FF;

/// The cycles of a microsecond, and of a period of the 16 MHz of the timer.
const US: u64 = 64;
const TICK: u64 = 4;

/// The acquisition times of TACQ, in microseconds.
const ACQUISITION: [u64; 6] = [3, 5, 10, 15, 20, 40];
/// The gains of GAIN.
const GAINS: [f64; 8] = [1.0 / 6.0, 1.0 / 5.0, 1.0 / 4.0, 1.0 / 3.0, 1.0 / 2.0, 1.0, 2.0, 4.0];
/// The internal reference.
const REFERENCE: f64 = 0.6;

/// tCONV, which is "<2 µs" (section 6.23.8.1). Each channel more made a scan
/// 4.44 µs longer, of which 3 µs are its acquisition time.
const CONVERSION: u64 = 92;
/// The time from START to STARTED.
const STARTING: u64 = 10 * US;
/// The time from CALIBRATEOFFSET to CALIBRATEDONE.
const CALIBRATION: u64 = 28 * US;

const BY: &str = "the SAADC";

#[derive(Clone, Copy)]
struct Channel {
    /// PSELP and PSELN.
    psel: [u32; 2],
    config: u32,
    limit: u32,
}

impl Channel {
    const RESET: Channel = Channel { psel: [0; 2], config: 0x0002_0000, limit: 0x7FFF_8000 };

    /// The acquisition time in microseconds.
    fn acquisition(&self) -> u64 {
        ACQUISITION[(self.config >> TACQ & 7) as usize]
    }

    /// LOW and HIGH.
    fn limits(&self) -> [i16; 2] {
        [self.limit as i16, (self.limit >> 16) as i16]
    }
}

/// The conversions that a SAMPLE started.
#[derive(Clone)]
struct Conversion {
    /// The channel that is converted, and those that are to follow.
    channel: usize,
    others: VecDeque<usize>,
    /// The cycle at which what is under way ends.
    ends: u64,
    /// The result, once the acquisition has ended.
    held: Option<i32>,
}

#[derive(Clone)]
pub(crate) struct Saadc {
    ram: Area,
    rails: Rails,
    /// The nets of the inputs that the package has.
    inputs: [Option<NetId>; 8],
    is_enabled: bool,
    channels: [Channel; CHANNELS],
    resolution: u32,
    oversample: u32,
    samplerate: u32,
    result: Dma,
    /// The buffer, from START to END.
    buffer: Option<Buffer>,
    /// The cycle of STARTED, from START on.
    starting: Option<u64>,
    /// Whether there was a START since it was reset.
    has_started: bool,
    conversion: Option<Conversion>,
    /// The sum of the samples to be averaged, and how many it has.
    sum: (i32, u32),
    /// The results that are to go to the buffer.
    results: VecDeque<i16>,
    /// The cycle of the next conversion by the internal timer.
    timer: Option<u64>,
    /// The cycle at which the calibration ends.
    calibrated: Option<u64>,
    /// Whether it has converted several channels since it was reset, for
    /// erratum 212.
    has_scanned: bool,
    is_powered: bool,
}

impl Saadc {
    pub fn new(ram: Area, rails: Rails, inputs: [Option<NetId>; 8]) -> Saadc {
        Saadc {
            ram,
            rails,
            inputs,
            is_enabled: false,
            channels: [Channel::RESET; CHANNELS],
            resolution: 1,
            oversample: 0,
            samplerate: 0,
            result: Dma::of_samples(),
            buffer: None,
            starting: None,
            has_started: false,
            conversion: None,
            sum: (0, 0),
            results: VecDeque::new(),
            timer: None,
            calibrated: None,
            has_scanned: false,
            is_powered: true,
        }
    }

    /// Start the conversions of a SAMPLE, whether the task or the timer has
    /// triggered it.
    fn sample(&mut self, cycle: u64, io: &mut Io) -> Result<(), Refused> {
        if self.starting.is_some() {
            return Err(Refused::Undefined("a SAMPLE of the SAADC before STARTED"));
        }
        if self.calibrated.is_some() {
            return Err(Refused::Undefined("a SAMPLE of the SAADC while it calibrates"));
        }
        if self.conversion.is_some() {
            io.undocumented("the SAADC's task SAMPLE during a conversion");
            return Ok(());
        }
        if self.buffer.is_none() {
            if self.has_started {
                return Err(Refused::Undefined("a SAMPLE of the SAADC after the last END"));
            }
            io.undocumented("the SAADC's task SAMPLE before any START");
        }
        let enabled = (0..CHANNELS).filter(|&n| self.channels[n].psel[0] != 0);
        let mut others: VecDeque<_> = enabled.collect();
        let bursts = others.iter().filter(|&&n| self.channels[n].config & BURST != 0).count();
        let is_scan = others.len() > 1;
        if is_scan && self.oversample != 0 && bursts != others.len() {
            return Err(Refused::Undefined("an average of the SAADC over several channels"));
        }
        let samples = 2 * others.len() as u32;
        if self.buffer.is_some_and(|buffer| buffer.taken + samples > buffer.size) {
            return Err(Refused::Undefined("a scan of the SAADC that its buffer has no room for"));
        }
        let channel = others.pop_front();
        let channel = channel.ok_or(Refused::Undefined("a SAMPLE of the SAADC without channel"))?;
        let one = self.channels[channel];
        if self.has_scanned && !is_scan && (bursts != 0 || one.acquisition() < 10) {
            return Err(Refused::Unmodelled(
                "the SAADC converting one channel after a scan, for which erratum 212 has a \
                 workaround",
            ));
        }
        self.has_scanned |= is_scan;
        let ends = cycle + one.acquisition() * US;
        self.conversion = Some(Conversion { channel, others, ends, held: None });
        Ok(())
    }

    /// The voltage of the input that `psel` selects.
    fn input(&self, psel: u32, bus: &mut BusCx) -> Result<Option<f64>, Refused> {
        let net = match psel {
            0 => return Err(Refused::Undefined("a differential channel without PSELN")),
            VDD | VDDHDIV5 => self.rails.vcc,
            input => self.inputs[input as usize - 1]
                .ok_or(Refused::Undefined("an input of the SAADC that the package lacks"))?,
        };
        if (1..=8).contains(&psel) && bus.shared::<Shared>().compared >> (psel - 1) & 1 != 0 {
            return Err(Refused::Undefined("the SAADC converting the input of a comparator"));
        }
        let volts = bus.nets.voltage(net, self.rails.gnd);
        if volts.is_none() {
            bus.report(match bus.nets.level(net) {
                Level::Floating => Finding::floating_input(net, bus.time(), BY),
                _ => Finding::unknown_input(net, bus.time(), BY),
            });
        }
        Ok(volts.map(|volts| if psel == VDDHDIV5 { volts / 5.0 } else { volts }))
    }

    /// Convert what `channel` has at its inputs (section 6.23.3).
    fn convert(&self, channel: Channel, bus: &mut BusCx) -> Result<i32, Refused> {
        let Channel { psel, config, .. } = channel;
        let is_differential = config & MODE != 0;
        let inputs = if is_differential { &psel[..] } else { &psel[..1] };
        if config & LADDERS != 0 {
            return Err(Refused::Unmodelled("the resistor ladders of the SAADC's inputs"));
        }
        if inputs.contains(&VDDHDIV5) && channel.acquisition() < 10 {
            return Err(Refused::Undefined("VDDHDIV5 with an acquisition time below 10 µs"));
        }
        let positive = self.input(psel[0], bus)?;
        let negative = if is_differential { self.input(psel[1], bus)? } else { Some(0.0) };
        let reference = if config & REFSEL != 0 {
            self.input(VDD, bus)?.map(|vdd| vdd / 4.0)
        } else {
            Some(REFERENCE)
        };
        let (Some(positive), Some(negative), Some(reference)) = (positive, negative, reference)
        else {
            return Ok(0);
        };
        let gain = GAINS[(config >> GAIN & 7) as usize];
        let range = 1 << (8 + 2 * self.resolution - u32::from(is_differential));
        let result = (positive - negative) * gain / reference * f64::from(range);
        Ok((result.round() as i32).clamp(-range, range - 1))
    }

    /// What is under way in the conversion has ended.
    fn conversion_step(&mut self, io: &mut Io) -> Result<(), Refused> {
        let Some(mut conversion) = self.conversion.take() else { return Ok(()) };
        let channel = self.channels[conversion.channel];
        let Some(sample) = conversion.held.take() else {
            conversion.held = Some(self.convert(channel, io.bus)?);
            conversion.ends += CONVERSION;
            self.conversion = Some(conversion);
            return Ok(());
        };
        io.event(DONE);
        self.sum.0 += sample;
        self.sum.1 += 1;
        if self.sum.1 == 1 << self.oversample {
            // "The RESOLUTION is applied before averaging".
            let result = (self.sum.0 >> self.oversample) as i16;
            self.sum = (0, 0);
            self.result(conversion.channel, result, io);
        } else if channel.config & BURST != 0 {
            conversion.others.push_front(conversion.channel);
        }
        if let Some(next) = conversion.others.pop_front() {
            conversion.ends += self.channels[next].acquisition() * US;
            self.conversion = Some(Conversion { channel: next, ..conversion });
        }
        Ok(())
    }

    /// `channel` has a `result` for the buffer.
    fn result(&mut self, channel: usize, result: i16, io: &mut Io) {
        io.event(RESULTDONE);
        let [low, high] = self.channels[channel].limits();
        let limits = channel as u32 * 8;
        if result >= high {
            io.event(LIMITH + limits);
        }
        if result <= low {
            io.event(LIMITL + limits);
        }
        if let Some(buffer) = &mut self.buffer {
            buffer.taken += 2;
            self.results.push_back(result);
            io.wake();
        }
    }

    fn stop(&mut self, io: &mut Io) {
        (self.conversion, self.starting) = (None, None);
        self.timer = None;
        self.calibrated = None;
        self.sum = (0, 0);
        self.results.clear();
        if self.buffer.take().is_some() {
            io.event(END);
        }
        io.event(STOPPED);
    }

    /// Refuse a change that the document wants before START.
    fn idle_check(&self) -> Result<(), Refused> {
        if self.buffer.is_some() || self.conversion.is_some() || self.calibrated.is_some() {
            return Err(Refused::Undefined("a change of how the SAADC converts as it does"));
        }
        Ok(())
    }

    fn channel_write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let channel = &mut self.channels[(offset / 16) as usize];
        match offset % 16 {
            psel @ (0 | 4) => {
                if value > VDD && value != VDDHDIV5 {
                    return Err(Refused::Undefined("a reserved input of the SAADC"));
                }
                channel.psel[psel as usize / 4] = value;
            }
            8 => {
                if value & !CONFIG_BITS != 0 || value >> TACQ & 7 > 5 {
                    return Err(Refused::Undefined("a reserved value of the SAADC's CONFIG"));
                }
                channel.config = value;
            }
            _ => channel.limit = value,
        }
        Ok(())
    }

    /// Turn the SAADC off or on, as the workarounds do.
    fn power(&mut self, value: u32, io: &mut Io) -> Result<(), Refused> {
        if value > 1 {
            return Err(Refused::NoModel);
        }
        if value == 0 {
            self.idle_check()?;
            *self = Saadc::new(self.ram, self.rails, self.inputs);
            io.reset();
        }
        self.is_powered = value == 1;
        Ok(())
    }
}

impl Model for Saadc {
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        if !self.is_enabled {
            return Err(Refused::Undefined("a task of the SAADC while it is not enabled"));
        }
        match task {
            START
                if self.buffer.is_some()
                    || self.conversion.is_some()
                    || self.calibrated.is_some() =>
            {
                return Err(Refused::Undefined("a START of the SAADC before its last END"));
            }
            START => {
                let buffer = self.result.buffer(self.ram)?;
                if buffer.size == 0 {
                    return Err(Refused::Undefined("a START of the SAADC without a buffer"));
                }
                self.buffer = Some(buffer);
                self.result.amount = 0;
                self.starting = Some(io.bus.cycle + STARTING);
                self.has_started = true;
            }
            SAMPLE => {
                self.sample(io.bus.cycle, io)?;
                if self.samplerate & TIMERS != 0 {
                    let enabled = self.channels.iter().filter(|channel| channel.psel[0] != 0);
                    let period = u64::from(self.samplerate & CC);
                    if enabled.count() > 1 || period < 80 {
                        return Err(Refused::Undefined(
                            "the SAADC's timer with several channels or a CC below 80",
                        ));
                    }
                    self.timer = Some(io.bus.cycle + period * TICK);
                }
            }
            STOP => self.stop(io),
            CALIBRATEOFFSET => {
                self.idle_check()?;
                self.calibrated = Some(io.bus.cycle + CALIBRATION);
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn next(&self, _: &Io) -> Option<u64> {
        let conversion = self.conversion.as_ref().map(|conversion| conversion.ends);
        [conversion, self.timer, self.calibrated, self.starting].into_iter().flatten().min()
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        let next = self.next(io);
        if self.conversion.as_ref().map(|conversion| conversion.ends) == next {
            return self.conversion_step(io);
        }
        if self.starting == next {
            self.starting = None;
            io.event(STARTED);
            return Ok(());
        }
        if self.calibrated == next {
            self.calibrated = None;
            io.event(CALIBRATEDONE);
            return Ok(());
        }
        let Some(cycle) = self.timer else { return Ok(()) };
        self.timer = Some(cycle + u64::from(self.samplerate & CC) * TICK);
        self.sample(cycle, io)
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        if !self.is_powered && offset != POWER {
            return Err(Refused::Undefined("a read of the SAADC while 0xFFC has it off"));
        }
        Ok(match offset {
            STATUS => self.conversion.is_some().into(),
            ENABLE => self.is_enabled.into(),
            CH..CH_END => {
                let channel = self.channels[((offset - CH) / 16) as usize];
                [channel.psel[0], channel.psel[1], channel.config, channel.limit]
                    [(offset as usize - CH as usize) % 16 / 4]
            }
            RESOLUTION => self.resolution,
            OVERSAMPLE => self.oversample,
            SAMPLERATE => self.samplerate,
            RESULT..RESULT_END => self.result.read(offset - RESULT)?,
            POWER => self.is_powered.into(),
            _ if HIDDEN.contains(&offset) => 0,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        if !self.is_powered && offset != POWER {
            return Err(Refused::Undefined("a write of the SAADC while 0xFFC has it off"));
        }
        // The limits only decide which events there are.
        let is_limit = (CH..CH_END).contains(&offset) && (offset - CH) % 16 == 12;
        let is_result = (RESULT..RESULT_END).contains(&offset);
        let is_same = offset == ENABLE && value == u32::from(self.is_enabled);
        if !is_limit && !is_result && !is_same {
            self.idle_check()?;
        }
        match offset {
            ENABLE if value > 1 => return Err(Refused::Undefined("a reserved value of ENABLE")),
            ENABLE => {
                self.is_enabled = value == 1;
                self.timer = None;
            }
            CH..CH_END => self.channel_write(offset - CH, value)?,
            RESOLUTION if value <= 3 => self.resolution = value,
            OVERSAMPLE if value <= 8 => {
                self.oversample = value;
                self.sum = (0, 0);
            }
            SAMPLERATE if value & !(TIMERS | CC) == 0 => self.samplerate = value,
            RESOLUTION | OVERSAMPLE | SAMPLERATE => {
                return Err(Refused::Undefined("a reserved value of a register of the SAADC"));
            }
            RESULT..RESULT_END => self.result.write(offset - RESULT, value)?,
            POWER => self.power(value, io)?,
            _ if HIDDEN.contains(&offset) && value == 0 => {}
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        self.buffer.is_some()
    }
}

/// Convert, and put the results into the buffer.
pub(crate) async fn run(cx: Cx<Block<Saadc>>) {
    join(store(&cx), interface::run(cx)).await;
}

async fn store(cx: &Cx<Block<Saadc>>) {
    loop {
        let next = cx.regs(|block| {
            let saadc = &mut block.model;
            let result = saadc.results.pop_front()?;
            Some((saadc.buffer?, result))
        });
        let Some((buffer, result)) = next else {
            cx.written().await;
            continue;
        };
        let address = buffer.address + buffer.done;
        let stored = cx.bus_write(address, Size::Half, u32::from(result as u16)).await;
        stored.expect("the buffer is in the RAM");
        cx.access(|block, bus| {
            block.drive(bus, |saadc, io| {
                let Some(buffer) = &mut saadc.buffer else { return Ok(()) };
                buffer.done += 2;
                saadc.result.amount = buffer.done / 2;
                if buffer.done == buffer.size {
                    saadc.buffer = None;
                    io.event(END);
                }
                Ok(())
            });
        });
    }
}
