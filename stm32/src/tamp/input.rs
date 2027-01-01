//! The detection of the tamper inputs, which the TAMP of the STM32G0 and the
//! STM32U5 and the RTC of the STM32F3 and the STM32F4 share.
//!
//! The registers of each say what a [`Setup`] has, and take the flags and the
//! timestamps that the detection gives: see [`crate::tamp`] and [`crate::rtc`].

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::oscillator::Oscillator;
use crate::rtc::calibration::Calibration;
use crate::rtc::{self, Prescaler};
use crate::{Context, Description, Pin, Shared};

/// TAMP_FLTCR's TAMPFLT, 0 for edge detection.
pub const TAMPFLT: u32 = 0b11 << 3;
/// Its TAMPPUDIS.
pub const TAMPPUDIS: u32 = 1 << 7;

/// The RTCCLK edges from the write that enables an input with filtering to its
/// first sample. A revision B STM32G071 on a NUCLEO-G071RB has the flag 289
/// edges after it with PREDIV_A 0, TAMPFREQ 7 and TAMPFLT 1: 30, 256 to the
/// second sample, and 3 ck_apre.
const FIRST_SAMPLE: u64 = 30;
/// ck_apre's ticks from a sample to the flag. RM0444 rev 6 section 31.3.4: "3
/// ck_apre cycles when TAMPFLT differs from 0x0".
const LATENCY: u64 = 3;
/// PREDIV_A + 1 after an RTC domain reset, which an RTC without a calendar
/// still has. RM0444 rev 6 section 30.6.5.
const PREDIV_A_RESET: u64 = 128;

/// The most tamper inputs that a chip has.
pub const MOST: usize = 8;

/// The signals by which the port of each tamper input learns that the detection
/// has the pin, while they are high.
pub const TAKEN: [&str; MOST] = [
    "TAMP_IN1_TAKEN",
    "TAMP_IN2_TAKEN",
    "TAMP_IN3_TAKEN",
    "TAMP_IN4_TAKEN",
    "TAMP_IN5_TAKEN",
    "TAMP_IN6_TAKEN",
    "TAMP_IN7_TAKEN",
    "TAMP_IN8_TAKEN",
];

/// What TAMP's registers have for the tamper inputs, and nothing else.
#[derive(Clone, Copy, Debug)]
pub struct Control {
    /// TAMPxE of TAMP_CR1.
    pub cr1: u32,
    /// TAMPxTRG, TAMPxMSK and TAMPxNOER of TAMP_CR2, from bits 24, 16 and 0.
    pub cr2: u32,
    /// TAMP_FLTCR.
    pub fltcr: u32,
}

/// What the registers set the tamper inputs up as. Bit `i` of a mask is input
/// `i + 1`'s.
#[derive(Clone, Copy, Debug)]
pub struct Setup {
    /// TAMPxE.
    pub enabled: u32,
    /// TAMPxTRG.
    pub trg: u32,
    /// TAMPxMSK.
    pub masked: u32,
    /// TAMPFREQ, TAMPFLT, TAMPPRCH and TAMPPUDIS, as TAMP_FLTCR has them.
    pub fltcr: u32,
    /// TAMPTS: a tamper event takes a timestamp.
    pub tampts: bool,
    /// An input enabled at its active level in edge detection is an event.
    pub at_enable: bool,
    /// With filtering, the flag rises with the last of the samples, unless the
    /// event takes a timestamp, and not `LATENCY` ticks of ck_apre later.
    pub at_sample: bool,
    /// The RTC's prescaler, if the RTC has a calendar.
    pub prescaler: Option<Prescaler>,
    /// What findings of the inputs name.
    pub by: &'static str,
}

impl Setup {
    /// Whether it selects level detection with filtering.
    fn filtering(&self) -> bool {
        self.fltcr & TAMPFLT != 0
    }

    /// The RTCCLK edges from one sample to the next: RM0444 rev 6 section
    /// 31.6.3, TAMPFREQ.
    fn period(&self) -> u64 {
        32_768 >> (self.fltcr & 0b111)
    }

    /// The samples in a row at the active level that make a tamper event:
    /// TAMPFLT.
    fn samples(&self) -> u32 {
        1 << (self.fltcr >> 3 & 0b11)
    }

    /// The RTCCLK edges for which the precharge pulls a pin up before each
    /// sample, unless TAMPPUDIS disables it: TAMPPRCH.
    fn precharge(&self) -> Option<u64> {
        (self.fltcr & TAMPPUDIS == 0).then(|| 1 << (self.fltcr >> 5 & 0b11))
    }

    /// The RTCCLK edge of the `n`th tick of ck_apre after edge `edge`: of the
    /// RTC's prescaler, or for an RTC without a calendar, of one that counts
    /// from the first edge at or after RTCEN with PREDIV_A at its reset value.
    /// The RTC refuses its timestamp while its prescaler stands.
    // TODO: measure on hardware where ck_apre ticks without a calendar (the
    // model: as above).
    fn ck_apre_tick_after(&self, edge: u64, n: u64, cx: &BusCx) -> Result<u64, PeripheralFault> {
        let prescaler = self.prescaler.unwrap_or_else(|| {
            let clock = rtc::rtcclk(cx).expect("tamper inputs are sampled on RTCCLK");
            let enabled_at = cx.shared::<Shared>().rtc.enabled_at;
            let from = clock.edge_at_or_after(enabled_at).unwrap_or(0);
            let calibration = Calibration::default();
            Prescaler { from: Some(from), divider: PREDIV_A_RESET, calibration }
        });
        prescaler.tick_after(edge, n).ok_or(PeripheralFault::Unmodelled {
            what: "level detection with filtering of a tamper input while the RTC's prescaler \
                   stands, in initialisation mode",
        })
    }
}

/// What the detection has found.
#[derive(Clone, Debug, Default)]
pub struct Found {
    /// The flags to raise, bit `i` for input `i + 1`.
    pub flags: u32,
    /// The RTCCLK edges of the tamper events that take a timestamp.
    pub stamps: Vec<u64>,
}

/// The sampling of a tamper input in level detection with filtering.
#[derive(Clone, Copy, Debug)]
struct Sampler {
    /// The RTCCLK edge of the next sample.
    next: u64,
    /// The samples in a row at the active level up to it.
    count: u32,
    /// The RTCCLK edge at which the flag rises, after enough of them.
    flags_at: Option<u64>,
}

/// A tamper input that a pin of the part's package carries.
#[derive(Clone, Copy, Debug)]
struct Input {
    pin: Pin,
    /// Its pad's GPIO, by its port's letter and its number.
    gpio: (char, usize),
    /// Its pad is in the RTC domain, and the detection sees the pin while
    /// TAMPxE is clear too, unless [`Setup::at_enable`].
    rtc_domain: bool,
    /// The driver of its signal in [`TAKEN`].
    taken: DriverId,
    /// The detection has the pin.
    has: bool,
    /// Whether the detection last saw the active level.
    seen: bool,
    /// The pin's level last read while TAMPxE is set, for the findings.
    level: Option<Level>,
    /// The driver of the precharge's pull-up.
    pull: DriverId,
    /// Its sampling, in level detection with filtering while TAMPxE is set.
    sampler: Option<Sampler>,
    /// The precharge pulls the pin up.
    pulling: bool,
    /// The RTCCLK edge at which the flag rises, after an event in edge
    /// detection that takes a timestamp.
    due: Option<u64>,
}

/// The tamper inputs by number, from 1, each if the part's package has its pin.
#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs([Option<Input>; MOST]);

impl Inputs {
    /// The inputs on the pads that `chip` gives them.
    pub fn new(chip: &Description, cx: &mut Context) -> Inputs {
        let mut inputs = [None; MOST];
        for (bit, pad) in chip.tamper_inputs.iter().enumerate() {
            let Some(pad) = pad else { continue };
            let (pin, gpio) = rtc::pad_pin(pad, cx);
            let net = cx.signal(TAKEN[bit]);
            let taken = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
            let now = cx.sim.now();
            cx.sim.nets_mut().drive(taken, Drive::Low, now);
            let pull = cx.sim.driver_add(pin.net, cx.pad_drivers.of(pad));
            inputs[bit] = Some(Input {
                pin,
                gpio,
                rtc_domain: chip.in_rtc_domain(pad),
                taken,
                has: false,
                seen: false,
                level: None,
                pull,
                sampler: None,
                pulling: false,
                due: None,
            });
        }
        Inputs(inputs)
    }

    /// The inputs that the package has a pin for, bit `i` for input `i + 1`.
    pub fn pinned(&self) -> u32 {
        (0..MOST).filter(|&bit| self.0[bit].is_some()).fold(0, |bits, bit| bits | 1 << bit)
    }

    /// The nets of the pins of the inputs `bits`.
    pub fn nets(&self, bits: u32) -> impl Iterator<Item = NetId> {
        let inputs = self.0.into_iter().enumerate();
        inputs
            .filter(move |(bit, _)| bits >> bit & 1 != 0)
            .filter_map(|(_, input)| input)
            .map(|input| input.pin.net)
    }

    /// Those of the inputs `bits` whose pin is high now.
    pub fn high(&self, bits: u32, cx: &BusCx) -> u32 {
        let now = cx.time();
        let high = |&bit: &usize| {
            self.0[bit].is_some_and(|input| {
                bits >> bit & 1 != 0 && cx.nets.reading_at(input.pin.input, now) == Level::High
            })
        };
        (0..MOST).filter(high).fold(0, |bits, bit| bits | 1 << bit)
    }

    /// Refuse a change of the inputs' setup from `was` to `new` that the model
    /// does not have. `clocked` says that RTCCLK runs.
    ///
    /// RM0444 rev 6 section 31.6.1 has an input's detection "configured before
    /// enabling the tamper detection". A change of TAMPxTRG in edge detection
    /// is taken, as an STM32G071 has it (see [`crate::tamp`]).
    pub fn change_check(
        &self,
        was: Control,
        new: Control,
        clocked: bool,
    ) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let on = new.cr1;
        if on & !self.pinned() != 0 {
            return refuse("a tamper input without a pin on the part's package (TAMP_CR1 TAMPxE)");
        }
        let filters = |control: Control| control.fltcr & TAMPFLT != 0;
        let kept = was.cr1 & on;
        let changes = (new.cr2 ^ was.cr2) & (kept << 24 | kept << 16 | kept) != 0;
        if was.cr1 != 0 && new.fltcr != was.fltcr || filters(was) && filters(new) && changes {
            return refuse(
                "a change of TAMP_FLTCR, or of TAMP_CR2 for an input with filtering, while a \
                 tamper input is enabled",
            );
        }
        if on != 0 && filters(new) && !clocked {
            return refuse("level detection with filtering of the tamper inputs without RTCCLK");
        }
        if !filters(new) && on & new.cr2 >> 16 != 0 {
            return refuse(
                "TAMP_CR2's TAMPxMSK in edge detection, which only level detection with \
                 filtering has",
            );
        }
        Ok(())
    }

    /// Refuse to enable the inputs `bits` on a pin that an output of the RTC
    /// drives, which has priority (RM0444 rev 6 table 153, RM0456 rev 7 table
    /// 635).
    pub fn outputs_check(&self, bits: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let driven = rtc::output::driven_nets(cx.shared::<Shared>());
        if self.nets(bits).any(|net| driven.contains(&net)) {
            return Err(PeripheralFault::Unmodelled {
                what: "a tamper input on a pin that an output of the RTC drives (TAMP_CR1 TAMPxE)",
            });
        }
        Ok(())
    }

    /// Note that an RTC domain reset has dropped what was due.
    pub fn domain_reset(&mut self) {
        for input in self.0.iter_mut().flatten() {
            (input.sampler, input.due) = (None, None);
        }
    }

    /// Note that a reset of the chip has put the drivers as at power-on.
    pub fn reset(&mut self) {
        self.0.iter_mut().flatten().for_each(|input| input.pulling = false);
    }

    /// Take the events of the inputs in edge detection whose level becomes the
    /// active one, as the pins are now. `flags` are the flags set.
    pub fn detect(
        &mut self,
        setup: &Setup,
        flags: u32,
        cx: &mut BusCx,
    ) -> Result<Found, PeripheralFault> {
        let mut found = Found::default();
        if setup.filtering() {
            return Ok(found);
        }
        let mut events = 0;
        let now = cx.time();
        for (bit, input) in self.0.iter_mut().enumerate() {
            let Some(input) = input else { continue };
            let on = setup.enabled >> bit & 1 != 0;
            let high = (on || input.rtc_domain) && {
                let level = cx.nets.reading_at(input.pin.input, now);
                if on && input.level != Some(level) {
                    input.level = Some(level);
                    if let Some(finding) =
                        Finding::unclear_input(level, input.pin.net, now, setup.by)
                    {
                        cx.report(finding);
                    }
                }
                level == Level::High
            };
            if !on {
                input.level = None;
            }
            let active = high != (setup.trg >> bit & 1 != 0);
            let seen = active && (on || !setup.at_enable);
            if on && seen && !input.seen {
                events |= 1 << bit;
            }
            input.seen = seen;
        }
        self.edge_events(events, setup, flags, &mut found, cx)?;
        Ok(found)
    }

    /// Take an event of each of the inputs `events` in edge detection: its flag
    /// at once, or with TAMPTS, a timestamp and the flag at the third tick of
    /// ck_apre (RM0444 rev 6 section 31.3.4). Then, "A new tamper occurring on
    /// the same pin during this period and as long as TAMPxF is set cannot be
    /// detected."
    pub fn edge_events(
        &mut self,
        events: u32,
        setup: &Setup,
        flags: u32,
        found: &mut Found,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if !setup.tampts {
            found.flags |= events;
            return Ok(());
        }
        for (bit, input) in self.0.iter_mut().enumerate() {
            let Some(input) = input else { continue };
            if events >> bit & 1 == 0 || input.due.is_some() || flags >> bit & 1 != 0 {
                continue;
            }
            let clock = rtc::rtcclk(cx);
            let edge = clock.and_then(|clock| clock.edge_at_or_before(cx.time()));
            let edge = edge.expect("the RTC refuses TAMPTS without a counting calendar");
            input.due = Some(setup.ck_apre_tick_after(edge, LATENCY, cx)?);
            found.stamps.push(edge);
        }
        Ok(())
    }

    /// Take the pins of the enabled inputs from their ports, and give back the
    /// others.
    pub fn pins_give(&mut self, enabled: u32, cx: &mut BusCx) {
        for (bit, input) in self.0.iter_mut().enumerate() {
            let Some(input) = input else { continue };
            let on = enabled >> bit & 1 != 0;
            if input.has == on {
                continue;
            }
            input.has = on;
            let (letter, number) = input.gpio;
            let inputs = cx.shared_mut::<Shared>().inputs.get_mut(&letter);
            let port = inputs.expect("the port of a tamper input is in the shared state");
            port.tamper = port.tamper & !(1 << number) | u16::from(on) << number;
            cx.drive(input.taken, if on { Drive::High } else { Drive::Low });
        }
    }

    /// Give and take the pins, start and stop the sampling, and take the
    /// samples and find the flags that are due. `flags` are the flags set.
    pub fn follow(
        &mut self,
        setup: &Setup,
        flags: u32,
        cx: &mut BusCx,
    ) -> Result<Found, PeripheralFault> {
        self.pins_give(setup.enabled, cx);
        let clock = rtc::rtcclk(cx).cloned();
        let edge = clock.as_ref().and_then(|clock| clock.edge_at_or_before(cx.time()));
        for (bit, input) in self.0.iter_mut().enumerate() {
            let Some(input) = input else { continue };
            let on = setup.enabled >> bit & 1 != 0 && setup.filtering();
            if !on {
                input.sampler = None;
            } else if input.sampler.is_none() {
                let edge = edge.expect("filtering is refused without RTCCLK");
                input.sampler =
                    Some(Sampler { next: edge + FIRST_SAMPLE, count: 0, flags_at: None });
            }
            if input.sampler.is_none() && input.pulling {
                input.pulling = false;
                cx.drive(input.pull, Drive::HighZ);
            }
        }
        let mut found = Found::default();
        let (Some(clock), Some(edge)) = (clock, edge) else { return Ok(found) };
        for (bit, input) in self.0.iter_mut().enumerate() {
            let Some(input) = input else { continue };
            if input.due.is_some_and(|due| due <= edge) {
                input.due = None;
                found.flags |= 1 << bit;
            }
            let flagged = (flags | found.flags) >> bit & 1 != 0;
            input.sampler_run(bit, flagged, edge, &clock, setup, &mut found, cx)?;
        }
        Ok(found)
    }

    /// Whether the detection needs RTCCLK's edges: it samples an input, or a
    /// flag is due.
    pub fn needs_clock(&self) -> bool {
        self.0.iter().flatten().any(|input| input.sampler.is_some() || input.due.is_some())
    }

    /// The RTCCLK edge at which the next sample, precharge or flag is due.
    pub fn next_edge(&self, setup: &Setup) -> Option<u64> {
        let precharge = setup.precharge();
        let inputs = self.0.iter().flatten();
        let sampled = inputs.clone().filter_map(|input| {
            let sampler = input.sampler?;
            let pull = precharge.filter(|_| !input.pulling).map(|edges| sampler.next - edges);
            [Some(sampler.next), sampler.flags_at, pull].into_iter().flatten().min()
        });
        sampled.chain(inputs.filter_map(|input| input.due)).min()
    }

    /// The nets of the pins of the enabled inputs in edge detection.
    pub fn watched(&self, setup: &Setup) -> Vec<NetId> {
        self.nets(if setup.filtering() { 0 } else { setup.enabled }).collect()
    }
}

impl Input {
    /// Take the samples of this input, number `bit`, whose flag is set with
    /// `flagged`, and find its flag, up to RTCCLK edge `edge`, and start the
    /// precharge before the next sample.
    #[expect(clippy::too_many_arguments, reason = "they are all of one step")]
    fn sampler_run(
        &mut self,
        bit: usize,
        flagged: bool,
        edge: u64,
        clock: &Oscillator,
        setup: &Setup,
        found: &mut Found,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(sampler) = &mut self.sampler else { return Ok(()) };
        let trg = setup.trg >> bit & 1 != 0;
        let masked = setup.masked >> bit & 1 != 0;
        let mut flagged = flagged;
        loop {
            if let Some(at) = sampler.flags_at
                && at <= edge
                && at <= sampler.next
            {
                sampler.flags_at = None;
                if !masked {
                    flagged = true;
                    found.flags |= 1 << bit;
                }
                continue;
            }
            if sampler.next > edge {
                break;
            }
            let at = sampler.next;
            let time = clock.edge(at).expect("RTCCLK runs");
            let level = cx.nets.reading_at(self.pin.input, time);
            if let Some(finding) = Finding::unclear_input(level, self.pin.net, time, setup.by) {
                cx.report(finding);
            }
            if self.pulling {
                self.pulling = false;
                cx.drive(self.pull, Drive::HighZ);
            }
            sampler.next += setup.period();
            // RM0444 rev 6 section 31.3.4: "A new tamper occurring on the same
            // pin during this period and as long as TAMPxF is set cannot be
            // detected."
            let blind = sampler.flags_at.is_some() || flagged && !masked;
            if blind || (level == Level::High) != trg {
                sampler.count = 0;
                continue;
            }
            sampler.count += 1;
            if sampler.count == setup.samples() {
                sampler.count = 0;
                sampler.flags_at = Some(match setup.at_sample && !setup.tampts {
                    true => at,
                    false => setup.ck_apre_tick_after(at, LATENCY, cx)?,
                });
                if setup.tampts {
                    found.stamps.push(at);
                }
            }
        }
        if let Some(edges) = setup.precharge()
            && !self.pulling
            && sampler.next - edges <= edge
        {
            self.pulling = true;
            cx.drive(self.pull, Drive::PullUp);
        }
        Ok(())
    }
}
