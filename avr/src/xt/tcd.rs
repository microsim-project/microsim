//! The 12-bit timer/counter type D. DS40002204A chapter 22.
//!
//! The counter is in [`counter`]. It runs on CLK_TCD, which comes from OSC20M
//! or is CLK_PER, so its outputs change between the edges of CLK_PER.
//!
//! OSC20M starts for the TCD if nothing else has it run, and goes on for it
//! (section 10.3.1).
//!
//! # Synchronisation
//!
//! No document says how long the registers take from one clock to the other.
//! The counter starts four cycles of CLK_TCD and two of CLK_TCD_SYNC after the
//! write of ENABLE, and a command takes effect two and two after its own, as in
//! Microchip's simulator without prescalers. What the counter does reaches the
//! registers with the second edge of CLK_PER after it.
//!
//! While the TCD is enabled its static registers do not change ("static
//! registers cannot be updated while TCD is enabled", section 22.3.3.1), and
//! while it is disabled a command does nothing. The simulator does the same.
//!
//! # Outputs
//!
//! An output that FAULTCTRL enables has its value of FAULTCTRL while the TCD is
//! disabled or an input event stops it. The pin is an output whatever DIR says,
//! as in the simulator. Otherwise the fuse TCD0CFG would not give the pins a
//! safe level after a reset.
//!
//! "If not, the first cycle after a Fault is detected can have the wrong
//! polarity" (section 22.3.3.7): a value of FAULTCTRL other than the output's
//! in its dead time faults with an input mode.
//!
//! # Inputs
//!
//! In one ramp mode an event that jumps to dead time B sets the counter to
//! CMPACLR, and one that jumps to dead time A does not end a TCD cycle, so OVF
//! is not set. Both are as in the simulator. So is that a software capture does
//! not set TRIGx. A capture waits until the high byte of the last one has been
//! read, and one that comes before that is lost.
//!
//! # Sleep
//!
//! The TCD stands still in standby and power-down mode, and its outputs stay
//! (section 22.3.6). An asynchronous event then faults, as no document says
//! whether it stops an output.
//!
//! # Silicon errata
//!
//! Each is a finding. Those of every chip, by the sections of DS80000886C:
//!
//! - 2.9.3: asynchronous events can be missed with CNTPRES.
//! - 2.9.4: input mode 7 does not work with a CMPASET of 0 or in dual slope
//!   mode.
//!
//! Those of some:
//!
//! - [`Erratum::TcdFalseEvents`]: its events can come falsely. One that a
//!   channel has is a finding, but for PROGEV with a delay of a cycle or more.
//! - [`Erratum::TcdAutoUpdate`]: AUPDATE does nothing.
//!
//! EXTCLK is not modelled and faults. The documents do not say what CMPOVR does
//! in dual slope mode, nor what blanking does to an asynchronous event.
// TODO: measure on an ATtiny1614 the delays above, the outputs without DIR, and
// whether an input event that jumps to dead time A sets OVF.

use counter::{
    ACLR, ASET, Action, BCLR, BSET, Config, Counter, Delay, MAX, Mode, Outcome, Phase, Setup,
    Values,
};
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::clkctrl::Oscillator;
use super::description::ModelledRegister;
use super::errata::{Errata, Erratum};
use super::events::{Generators, HEARD, USED};
use super::pins::{Drives, Output, Shared};
use super::temp::Temp;

mod counter;

const CTRLA: u32 = 0x00;
const CTRLB: u32 = 0x01;
const CTRLC: u32 = 0x02;
const CTRLD: u32 = 0x03;
const CTRLE: u32 = 0x04;
const EVCTRLA: u32 = 0x08;
const EVCTRLB: u32 = 0x09;
const INTCTRL: u32 = 0x0C;
const INTFLAGS: u32 = 0x0D;
const STATUS: u32 = 0x0E;
const INPUTCTRLA: u32 = 0x10;
const INPUTCTRLB: u32 = 0x11;
pub const FAULTCTRL: u32 = 0x12;
const DLYCTRL: u32 = 0x14;
const DLYVAL: u32 = 0x15;
const DITCTRL: u32 = 0x18;
const DITVAL: u32 = 0x19;
const DBGCTRL: u32 = 0x1E;
const CAPTUREA: u32 = 0x22;
const CAPTUREB_HIGH: u32 = 0x25;
const CMPASET: u32 = 0x28;
const CMPBCLR_HIGH: u32 = 0x2F;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 22.4. STATUS reads as ready soon after a reset, and
/// FAULTCTRL has its value from a fuse.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("CTRLB", CTRLB),
    zeroed("CTRLC", CTRLC),
    zeroed("CTRLD", CTRLD),
    zeroed("CTRLE", CTRLE),
    zeroed("EVCTRLA", EVCTRLA),
    zeroed("EVCTRLB", EVCTRLB),
    zeroed("INTCTRL", INTCTRL),
    zeroed("INTFLAGS", INTFLAGS),
    zeroed("STATUS", STATUS),
    zeroed("INPUTCTRLA", INPUTCTRLA),
    zeroed("INPUTCTRLB", INPUTCTRLB),
    zeroed("FAULTCTRL", FAULTCTRL),
    zeroed("DLYCTRL", DLYCTRL),
    zeroed("DLYVAL", DLYVAL),
    zeroed("DITCTRL", DITCTRL),
    zeroed("DITVAL", DITVAL),
    zeroed("DBGCTRL", DBGCTRL),
    zeroed("CAPTUREA", CAPTUREA),
    zeroed("CAPTUREB", 0x24),
    zeroed("CMPASET", CMPASET),
    zeroed("CMPACLR", 0x2A),
    zeroed("CMPBSET", 0x2C),
    zeroed("CMPBCLR", 0x2E),
];

/// The bits of CTRLA. Section 22.5.1.
const CLKSEL: u8 = 0b11 << 5;
const CNTPRES: u8 = 0b11 << 3;
const SYNCPRES: u8 = 0b11 << 1;
const ENABLE: u8 = 1 << 0;

/// The bits of CTRLC. Section 22.5.3.
const CMPDSEL: u8 = 1 << 7;
const CMPCSEL: u8 = 1 << 6;
const FIFTY: u8 = 1 << 3;
const AUPDATE: u8 = 1 << 1;
const CMPOVR: u8 = 1 << 0;

/// The bits of CTRLE. Section 22.5.5.
const DISEOC: u8 = 1 << 7;
const SCAPTUREB: u8 = 1 << 4;
const SCAPTUREA: u8 = 1 << 3;
const RESTART: u8 = 1 << 2;
const SYNC: u8 = 1 << 1;
const SYNCEOC: u8 = 1 << 0;

/// The bits of EVCTRLx. Section 22.5.6.
const CFG: u8 = 0b11 << 6;
const FILTERON: u8 = 1 << 6;
const ASYNCON: u8 = 2 << 6;
const EDGE: u8 = 1 << 4;
const ACTION: u8 = 1 << 2;
const TRIGEI: u8 = 1 << 0;

/// The bits of INTCTRL and INTFLAGS. TRIGB follows TRIGA. Section 22.5.9.
const TRIGA: u8 = 1 << 2;
const TRIG: u8 = 0b11 << 2;
const OVF: u8 = 1 << 0;

/// The bits of STATUS. PWMACTB follows PWMACTA. Section 22.5.10.
const PWMACTA: u8 = 1 << 6;
const PWMACT: u8 = 0b11 << 6;
const CMDRDY: u8 = 1 << 1;
const ENRDY: u8 = 1 << 0;

/// The bits of DLYCTRL. Section 22.5.14.
const DLYPRESC_SHIFT: u8 = 4;
const DLYTRIG_SHIFT: u8 = 2;
const DLYSEL: u8 = 0b11;

/// The places of the events in what the TCD generates, one bit each.
const PROGEV: u32 = 1 << 3;

/// The cycles of CLK_TCD, and those of CLK_TCD_SYNC, that a command takes to
/// the counter, and those of the former that ENABLE takes more.
const COMMAND_CYCLES: u64 = 2;
const COMMAND_TICKS: u64 = 2;
const ENABLE_CYCLES: u64 = 2;

/// What the TCD is connected to.
#[derive(Clone, Debug)]
pub struct Wires {
    /// WOA to WOD.
    pub outputs: [Output; 4],
    /// The nets of the input events A and B.
    pub inputs: [NetId; 2],
    /// CMPBCLR, CMPASET, CMPBSET and PROGEV.
    pub generators: Generators,
    /// WOA and WOB for the CCL.
    pub waveforms: Generators,
}

/// The vectors of its interrupts.
#[derive(Clone, Copy, Debug)]
pub struct Interrupts {
    pub overflow: u32,
    pub trigger: u32,
}

/// What the chip gives the TCD.
#[derive(Clone, Copy, Debug)]
pub struct Settings {
    pub osc20m: Oscillator,
    /// The fuse TCD0CFG.
    pub fault: u8,
    pub errata: Errata,
}

/// What is on its way to the counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Request {
    Enable,
    Disable,
    /// The bits of CTRLE.
    Command(u8),
}

/// What is on its way to the registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Report {
    /// Bits of INTFLAGS.
    Flags(u8),
    /// Bits of STATUS that become set.
    Status(u8),
    Capture(usize, u16),
}

/// The registers. Its cycles are those of CLK_TCD.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    interrupts: Interrupts,
    wires: Wires,
    settings: Settings,
    ctrla: u8,
    ctrlb: u8,
    ctrlc: u8,
    ctrld: u8,
    evctrl: [u8; 2],
    intctrl: u8,
    intflags: u8,
    /// The cycles in which OVF and one of TRIGA and TRIGB were last set.
    raised: [u64; 2],
    status: u8,
    inputctrl: [u8; 2],
    faultctrl: u8,
    dlyctrl: u8,
    dlyval: u8,
    ditctrl: u8,
    ditval: u8,
    dbgctrl: u8,
    captures: [u16; 2],
    /// Those whose high byte has not been read.
    unread: [bool; 2],
    compares: [u16; 4],
    temp: Temp,
    /// The counter, while it runs.
    counter: Option<Counter>,
    /// The cycle of the counter's last tick.
    ticked: u64,
    requests: Vec<(u64, Request)>,
    reports: Vec<(u64, Report)>,
    /// What waits for the end of the TCD cycle: SYNCEOC and DISEOC.
    at_end: u8,
    /// The levels of WOA and WOB that PWMACTx has seen.
    levels: [bool; 2],
    /// What each output's pin was told last.
    driven: [Drives; 4],
    /// The false events of the erratum have been reported.
    is_reported: bool,
    asleep: bool,
    /// The cycle in which it last fell asleep.
    slept: u64,
}

pub type Tcd = Async<Regs>;

/// The TCD at `base`.
pub fn new(base: u16, interrupts: Interrupts, wires: Wires, settings: Settings) -> Tcd {
    let regs = Regs {
        base: base.into(),
        interrupts,
        wires,
        settings,
        ctrla: 0,
        ctrlb: 0,
        ctrlc: 0,
        ctrld: 0,
        evctrl: [0; 2],
        intctrl: 0,
        intflags: 0,
        raised: [0; 2],
        status: CMDRDY | ENRDY,
        inputctrl: [0; 2],
        faultctrl: settings.fault,
        dlyctrl: 0,
        dlyval: 0,
        ditctrl: 0,
        ditval: 0,
        dbgctrl: 0,
        captures: [0; 2],
        unread: [false; 2],
        compares: [0; 4],
        temp: Temp::default(),
        counter: None,
        ticked: 0,
        requests: Vec::new(),
        reports: Vec::new(),
        at_end: 0,
        levels: [false; 2],
        driven: [Drives::default(); 4],
        is_reported: false,
        asleep: false,
        slept: 0,
    };
    Async::new(regs, behaviour)
}

/// Do in each cycle what others can tell that the TCD did, and take in its
/// events.
async fn behaviour(cx: Cx<Regs>) {
    let inputs = cx.regs(|regs| regs.wires.inputs);
    loop {
        let wake = cx.access(|regs, bus| {
            regs.advance(bus);
            regs.listen(bus);
            regs.show(bus);
            regs.wake()
        });
        let mut waits: Vec<Wait<_>> = vec![cx.written()];
        if cx.regs(|regs| regs.counter.is_some()) {
            waits.extend(inputs.map(|net| cx.changed(net)));
        }
        waits.extend(wake.map(|cycle| cx.until(cycle)));
        first(waits).await;
    }
}

impl Regs {
    fn is_enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    /// The cycles of CLK_TCD in one of CLK_TCD_SYNC.
    fn tick(&self) -> u64 {
        1 << ((self.ctrla & SYNCPRES) >> 1)
    }

    fn mode(&self) -> Mode {
        [Mode::OneRamp, Mode::TwoRamp, Mode::FourRamp, Mode::DualSlope][usize::from(self.ctrlb)]
    }

    /// What the static registers say.
    fn config(&self) -> Config {
        let inputs = [0, 1].map(|input| {
            let (evctrl, mode) = (self.evctrl[input], self.inputctrl[input]);
            let action = if evctrl & TRIGEI != 0 { Action::of(mode) } else { None };
            Setup {
                action: action.unwrap_or_default(),
                is_filtered: evctrl & CFG == FILTERON,
                is_asynchronous: evctrl & CFG == ASYNCON,
            }
        });
        let division = [1, 4, 32][usize::from((self.ctrla & CNTPRES) >> 3)];
        Config { mode: self.mode(), division, inputs }
    }

    /// What the double-buffered registers say.
    fn values(&self) -> Values {
        let ticks = u32::from(self.dlyval) << (self.dlyctrl >> DLYPRESC_SHIFT & 0b11);
        Values {
            compares: self.compares,
            dither_select: self.ditctrl,
            dither: self.ditval,
            delay: match self.dlyctrl & DLYSEL {
                0 => Delay::Off,
                1 => Delay::Blanking,
                _ => Delay::Event,
            },
            delay_trigger: usize::from(self.dlyctrl >> DLYTRIG_SHIFT & 0b11),
            delay_ticks: ticks,
        }
    }

    /// The cycle that the second edge of CLK_PER after the cycle `cycle` is in.
    fn arrival(cycle: u64, cx: &BusCx) -> u64 {
        let after = cx.clock.time_of_edge(cycle) + Time::from_ps(1);
        let clock = cx.chip_clock();
        let arrives = clock.time_of_edge(clock.edge_at_or_after(after) + 1);
        let next = cx.clock.edge_at_or_after(arrives);
        if cx.clock.time_of_edge(next) == arrives { next } else { next - 1 }
    }

    /// Have the registers hear of `report`, which the counter made in `cycle`.
    fn report(&mut self, cycle: u64, report: Report, cx: &BusCx) {
        self.reports.push((Self::arrival(cycle, cx), report));
    }

    /// Have the counter and what is on its way get up to now.
    fn advance(&mut self, cx: &mut BusCx) {
        while !self.asleep {
            let next = self.wake().filter(|&cycle| cycle <= cx.cycle);
            let Some(cycle) = next else { break };
            if let Err(fault) = self.reach(cycle, cx) {
                cx.fault(fault);
                self.counter = None;
                return;
            }
        }
        // The time since is quiet.
        let tick = self.tick();
        if let Some(counter) = self.counter.as_mut().filter(|_| !self.asleep) {
            let ticks = cx.cycle.saturating_sub(self.ticked) / tick;
            counter.skip(ticks);
            self.ticked += ticks * tick;
        }
    }

    /// The next cycle with something to do.
    fn wake(&self) -> Option<u64> {
        if self.asleep {
            return None;
        }
        let quiet = self.counter.as_ref().and_then(Counter::quiet);
        let tick = quiet.map(|ticks| self.ticked + u64::from(ticks) * self.tick());
        let requests = self.requests.iter().map(|&(at, _)| at);
        let reports = self.reports.iter().map(|&(at, _)| at);
        tick.into_iter().chain(requests).chain(reports).min()
    }

    /// Do what there is to do in `cycle`, the next that has something.
    fn reach(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let tick = self.tick();
        if let Some(mut counter) = self.counter.take() {
            let ticks = (cycle - self.ticked) / tick;
            self.ticked += ticks * tick;
            if counter.quiet().is_some_and(|quiet| u64::from(quiet) == ticks) {
                counter.skip(ticks - 1);
                let outcome = counter.tick()?;
                self.counter = Some(counter);
                self.follow(cycle, outcome, cx)?;
            } else {
                counter.skip(ticks);
                self.counter = Some(counter);
            }
        }
        for (_, request) in self.requests.extract_if(.., |(at, _)| *at <= cycle).collect::<Vec<_>>()
        {
            self.serve(cycle, request, cx)?;
        }
        for (at, report) in self.reports.extract_if(.., |(at, _)| *at <= cycle) {
            match report {
                Report::Flags(flags) => {
                    self.raised[0] = if flags & OVF != 0 { at } else { self.raised[0] };
                    self.raised[1] = if flags & TRIG != 0 { at } else { self.raised[1] };
                    self.intflags |= flags;
                }
                Report::Status(status) => self.status |= status,
                Report::Capture(input, count) => {
                    if !std::mem::replace(&mut self.unread[input], true) {
                        self.captures[input] = count;
                    }
                }
            }
        }
        self.watch(cycle, cx);
        Ok(())
    }

    /// Do what `outcome` of the counter's tick in `cycle` says.
    fn follow(
        &mut self,
        cycle: u64,
        outcome: Outcome,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let mut flags = if outcome.ended { OVF } else { 0 };
        for input in (0..2).filter(|input| outcome.triggered >> input & 1 != 0) {
            flags |= TRIGA << input;
            if self.evctrl[input] & ACTION != 0 {
                self.report(cycle, Report::Capture(input, outcome.count), cx);
            }
        }
        if flags != 0 {
            self.report(cycle, Report::Flags(flags), cx);
        }
        if !outcome.ended {
            return Ok(());
        }
        let at_end = std::mem::take(&mut self.at_end);
        if at_end & SYNCEOC != 0 {
            self.load()?;
            self.report(cycle, Report::Status(CMDRDY), cx);
        }
        if at_end & DISEOC != 0 {
            self.stop(cycle, cx);
        }
        Ok(())
    }

    /// Have the counter take the double-buffered registers in.
    fn load(&mut self) -> Result<(), PeripheralFault> {
        self.check_values()?;
        let values = self.values();
        self.counter.as_mut().map_or(Ok(()), |counter| counter.load(values))
    }

    fn stop(&mut self, cycle: u64, cx: &mut BusCx) {
        Self::clock_release(cx);
        self.counter = None;
        self.levels = [false; 2];
        self.ctrla &= !ENABLE;
        // What waits for the counter has nothing to wait for.
        self.at_end = 0;
        self.report(cycle, Report::Status(ENRDY | CMDRDY), cx);
    }

    /// Do `request`, which reaches the counter in `cycle`.
    fn serve(
        &mut self,
        cycle: u64,
        request: Request,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match request {
            Request::Enable => {
                let mut counter = Counter::new(self.config(), self.values());
                for input in 0..2 {
                    counter.assert(input, self.is_asserted(input, cx));
                }
                self.counter = Some(counter);
                self.ticked = cycle;
                self.report(cycle, Report::Status(ENRDY), cx);
            }
            Request::Disable => self.stop(cycle, cx),
            Request::Command(command) => {
                self.at_end |= command & (DISEOC | SYNCEOC);
                if command & SYNC != 0 {
                    self.load()?;
                }
                let Some(counter) = &mut self.counter else { return Ok(()) };
                let count = counter.count();
                if command & RESTART != 0 {
                    counter.restart()?;
                }
                for (input, bit) in [SCAPTUREA, SCAPTUREB].into_iter().enumerate() {
                    if command & bit != 0 {
                        self.report(cycle, Report::Capture(input, count), cx);
                    }
                }
                if command & !DISEOC != 0 && command & SYNCEOC == 0 {
                    self.report(cycle, Report::Status(CMDRDY), cx);
                }
            }
        }
        Ok(())
    }

    /// Whether the event of `input` is active. Section 22.5.6.
    fn is_asserted(&self, input: usize, cx: &BusCx) -> bool {
        let level = cx.nets.level(self.wires.inputs[input]).bit() == Some(true);
        self.evctrl[input] & TRIGEI != 0 && level == (self.evctrl[input] & EDGE != 0)
    }

    /// Take the events in as they are now.
    fn listen(&mut self, cx: &mut BusCx) {
        for input in 0..2 {
            let is_asserted = self.is_asserted(input, cx);
            let is_asynchronous = self.evctrl[input] & CFG == ASYNCON;
            let Some(counter) = &mut self.counter else { return };
            let before = counter.is_stopped(0) || counter.is_stopped(1);
            counter.assert(input, is_asserted);
            let after = counter.is_stopped(0) || counter.is_stopped(1);
            if self.asleep && is_asynchronous && before != after {
                cx.fault(PeripheralFault::Unmodelled {
                    what: "an asynchronous event for the TCD in a sleep mode that stops it",
                });
            }
        }
        self.watch(cx.cycle, cx);
    }

    /// The level of WOA or WOB. Section 22.3.3.7.
    fn level(&self, output: usize) -> bool {
        let fault = self.faultctrl >> output & 1 != 0;
        let Some(counter) = &self.counter else { return fault };
        if counter.is_stopped(output) {
            return fault;
        }
        let is_on = counter.is_on(output);
        if self.ctrlc & CMPOVR == 0 {
            return is_on;
        }
        // Tables 22-12 and 22-13.
        let bit = match self.mode() {
            Mode::OneRamp => 2 * output + usize::from(!is_on),
            _ => match counter.phase() {
                Phase::DeadA => 0,
                Phase::OnA => 1,
                Phase::DeadB => 2,
                Phase::OnB => 3,
            },
        };
        self.ctrld >> (4 * output + bit) & 1 != 0
    }

    /// Note for PWMACTx which outputs changed in `cycle`.
    fn watch(&mut self, cycle: u64, cx: &BusCx) {
        if self.counter.is_none() {
            return;
        }
        for output in 0..2 {
            let level = self.level(output);
            if std::mem::replace(&mut self.levels[output], level) != level {
                self.report(cycle, Report::Status(PWMACTA << output), cx);
            }
        }
    }

    /// Give the outputs to their pins, and the events to their channels.
    fn show(&mut self, cx: &mut BusCx) {
        let levels = [self.level(0), self.level(1)];
        let selected = [CMPCSEL, CMPDSEL].map(|bit| usize::from(self.ctrlc & bit != 0));
        for output in 0..4 {
            let level = match output {
                0 | 1 => levels[output],
                _ if self.counter.is_none() => self.faultctrl >> output & 1 != 0,
                _ => levels[selected[output - 2]],
            };
            let drives = if self.faultctrl >> (4 + output) & 1 != 0 {
                Drives { value: Some(level), is_output: true, ..Drives::default() }
            } else {
                Drives::default()
            };
            if std::mem::replace(&mut self.driven[output], drives) != drives {
                self.wires.outputs[output].drive(drives, cx);
            }
        }
        let waveforms = u32::from(levels[0]) | u32::from(levels[1]) << 1;
        self.wires.waveforms.pass_on(waveforms, cx);
        let events = self.counter.as_ref().map_or(0, Counter::events);
        self.wires.generators.pass_on(events, cx);
        self.check_events(cx);
    }

    /// Report the events that silicon gives falsely, once. "Use the delayed
    /// event functionality with a minimum of one cycle delay" (DS80000886C
    /// section 2.9.1).
    fn check_events(&mut self, cx: &mut BusCx) {
        let used = self.wires.generators.used();
        if self.counter.is_none() || used == 0 {
            return;
        }
        let delay = self.values();
        if used & PROGEV != 0 && delay.delay == Delay::Off {
            cx.fault(PeripheralFault::Unmodelled {
                what: "the event PROGEV without the delay that it is part of (TCD.DLYCTRL.DLYSEL)",
            });
            return;
        }
        let is_delayed = delay.delay == Delay::Event && delay.delay_ticks != 0;
        let is_false = used & !PROGEV != 0 || !is_delayed;
        let is_false = is_false && self.settings.errata.has(Erratum::TcdFalseEvents);
        if is_false && !std::mem::replace(&mut self.is_reported, true) {
            let by = "an event of the TCD without a delay, which can come falsely,";
            cx.report(Finding::erratum(cx.moment(), by));
        }
    }

    /// Refuse compare values that have no defined effect.
    fn check_values(&self) -> Result<(), PeripheralFault> {
        let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
        let config = self.config();
        let is_ordered = self.compares.is_sorted();
        if config.mode == Mode::OneRamp
            && !is_ordered
            && config.inputs.iter().any(|input| input.action.uses_phase())
        {
            return unmodelled(
                "input modes 1 and 8 in one ramp mode with compare values out of order",
            );
        }
        if config.mode == Mode::DualSlope && self.compares[ASET] == 0 {
            return unmodelled("a CMPASET of 0 in dual slope mode");
        }
        if config.mode == Mode::DualSlope && self.ditval != 0 {
            return unmodelled("dithering in dual slope mode, which does not support it,");
        }
        if config.inputs[0].is_asynchronous && self.dlyctrl & DLYSEL == 1 {
            return unmodelled("an asynchronous event with input blanking (TCD.EVCTRLA)");
        }
        Ok(())
    }

    /// Refuse a setup that has no defined effect, and report one that silicon
    /// does not do.
    fn check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let config = self.config();
        let is_dual = config.mode == Mode::DualSlope;
        if self.ctrlc & CMPOVR != 0 && is_dual {
            return Err(PeripheralFault::Unmodelled {
                what: "CMPOVR in dual slope mode (TCD.CTRLC)",
            });
        }
        for (input, setup) in config.inputs.into_iter().enumerate() {
            if !setup.action.is_valid(config.mode) {
                return Err(PeripheralFault::Undefined {
                    what: "an input mode that does not work in this waveform generation mode \
                           (DS40002204A table 22-5)",
                });
            }
            let is_affected =
                |output: usize| output == input || (4..=7).contains(&self.inputctrl[input]);
            let is_wrong = |output: usize| {
                // WOC and WOD are one of the others.
                let others = [CMPCSEL, CMPDSEL].map(|bit| usize::from(self.ctrlc & bit != 0));
                let faults = [Some(output), (others[0] == output).then_some(2)];
                let faults = faults.into_iter().chain([(others[1] == output).then_some(3)]);
                let mut faults = faults.flatten();
                faults.any(|at| {
                    let is_used = self.faultctrl >> (4 + at) & 1 != 0;
                    is_used && !self.idles_at(output, self.faultctrl >> at & 1 != 0)
                })
            };
            if setup.action != Action::None
                && (0..2).any(|output| is_affected(output) && is_wrong(output))
            {
                return Err(PeripheralFault::Undefined {
                    what: "an input event with a value of FAULTCTRL other than that of the \
                           output's dead time, whose first cycle can have the wrong polarity",
                });
            }
            let mut report = |by| cx.report(Finding::erratum(cx.time(), by));
            if setup.is_asynchronous && self.evctrl[input] & TRIGEI != 0 && config.division != 1 {
                report("asynchronous events for the TCD with a counter prescaler");
            }
            if setup.action == Action::WaitSoftware && (is_dual || self.compares[ASET] == 0) {
                report("input mode 7 of the TCD with a CMPASET of 0 or in dual slope mode");
            }
        }
        self.check_values()
    }

    /// Whether `output` is `level` in its dead times.
    fn idles_at(&self, output: usize, level: bool) -> bool {
        if self.ctrlc & CMPOVR == 0 {
            return !level;
        }
        let values = self.ctrld >> (4 * output);
        let bits: &[usize] = match self.mode() {
            Mode::OneRamp => &[[1], [3]][output],
            _ => &[0, 2],
        };
        bits.iter().all(|&bit| (values >> bit & 1 != 0) == level)
    }

    /// Write `value` to CTRLA. Its other bits are enable-protected.
    fn control_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let enable = value & ENABLE != 0;
        if (enable != self.is_enabled() || !enable) && self.is_changing(cx) {
            return Ok(());
        }
        if self.is_enabled() {
            if !enable {
                self.ctrla &= !ENABLE;
                self.status &= !ENRDY;
                self.request(Request::Disable, 0, cx);
            }
            return Ok(());
        }
        if value & CNTPRES == CNTPRES {
            return Err(PeripheralFault::Undefined {
                what: "a reserved counter prescaler (TCD.CTRLA.CNTPRES)",
            });
        }
        self.ctrla = value & (CLKSEL | CNTPRES | SYNCPRES | ENABLE);
        if !enable {
            return Ok(());
        }
        let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
        let source = match (value & CLKSEL) >> 5 {
            0 => {
                let hz = self.settings.osc20m.rate.hz;
                OscillatorSource::Phased { hz, phase: cx.time(), lead: None }
            }
            1 => {
                return Err(PeripheralFault::Undefined {
                    what: "a reserved clock (TCD.CTRLA.CLKSEL)",
                });
            }
            2 => return unmodelled("a clock from EXTCLK (TCD.CTRLA.CLKSEL)"),
            _ => OscillatorSource::Chip,
        };
        self.check(cx)?;
        cx.oscillator_switch(cx.domain(), source);
        self.is_reported = false;
        self.status &= !ENRDY;
        let starts = self.clock_request(cx);
        self.request(Request::Enable, ENABLE_CYCLES + starts, cx);
        Ok(())
    }

    /// Request OSC20M if that is the clock, and return how many cycles it takes
    /// until it runs.
    fn clock_request(&self, cx: &mut BusCx) -> u64 {
        if self.ctrla & CLKSEL != 0 {
            return 0;
        }
        let now = cx.time();
        let Oscillator { rate, start_up } = self.settings.osc20m;
        let ready = cx.shared::<Shared>().osc20m.unwrap_or(now + start_up);
        cx.shared_mut::<Shared>().osc20m_user = Some(ready);
        let left = ready.max(now) - now;
        (u128::from(left.as_ps()) * u128::from(rate.hz)).div_ceil(1_000_000_000_000) as u64
    }

    /// Request OSC20M no longer.
    fn clock_release(cx: &mut BusCx) {
        if cx.shared::<Shared>().osc20m_user.is_some() {
            cx.shared_mut::<Shared>().osc20m_user = None;
        }
    }

    /// Whether ENABLE is still on its way to the counter, which is a finding
    /// for a register whose write is lost with that.
    fn is_changing(&self, cx: &mut BusCx) -> bool {
        let is_changing = self.status & ENRDY == 0;
        if is_changing {
            let by = "a write to a register of the TCD while ENABLE is on its way (STATUS.ENRDY)";
            cx.report(Finding::busy(cx.time(), by));
        }
        is_changing
    }

    /// Have `request` reach the counter, `cycles` later than a command.
    fn request(&mut self, request: Request, cycles: u64, cx: &BusCx) {
        let mut at = cx.cycle + COMMAND_CYCLES + cycles;
        if self.counter.is_some() {
            at = self.ticked + (at - self.ticked).next_multiple_of(self.tick());
        }
        at += COMMAND_TICKS * self.tick();
        self.requests.push((at, request));
    }

    /// Write `value` to CTRLE. A command does nothing while the TCD is disabled
    /// or another is on its way.
    fn command(&mut self, value: u8, cx: &BusCx) {
        if !self.is_enabled() {
            return;
        }
        let mut accepted = 0;
        if self.status & ENRDY != 0 {
            accepted |= value & DISEOC;
        }
        if self.status & CMDRDY != 0 {
            accepted |= value & (SCAPTUREB | SCAPTUREA | RESTART | SYNC | SYNCEOC);
        }
        if accepted & DISEOC != 0 {
            self.status &= !ENRDY;
        }
        if accepted & !DISEOC != 0 {
            self.status &= !CMDRDY;
        }
        if accepted != 0 {
            self.request(Request::Command(accepted), 0, cx);
        }
    }

    /// Report a write to a double-buffered register while the counter may take
    /// it in. Section 22.3.3.1.
    fn check_buffer(&self, cx: &mut BusCx) {
        if self.is_enabled() && self.status & CMDRDY == 0 {
            let by = "a double-buffered register of the TCD during a synchronisation \
                      (STATUS.CMDRDY)";
            cx.report(Finding::busy(cx.time(), by));
        }
    }

    /// Write `byte` to a byte of the compare registers.
    fn compare_write(&mut self, offset: u32, byte: u8, cx: &mut BusCx) {
        self.check_buffer(cx);
        let (at, is_high) = ((offset / 2) as usize, offset & 1 != 0);
        let Some(value) = self.temp.write(byte, is_high) else { return };
        self.compares[at] = value & MAX;
        let is_fifty = self.ctrlc & FIFTY != 0;
        if is_fifty && matches!(at, BSET | BCLR) {
            self.compares[at - BSET] = value & MAX;
        }
        if self.ctrlc & AUPDATE == 0 || at != BCLR && !(is_fifty && at == ACLR) {
            return;
        }
        if self.settings.errata.has(Erratum::TcdAutoUpdate) {
            let by = "AUPDATE of the TCD, which does not work,";
            cx.report(Finding::erratum(cx.time(), by));
        } else {
            self.command(SYNCEOC, cx);
        }
    }

    /// Write `value` to the static register at `offset`.
    fn static_write(
        &mut self,
        offset: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_enabled() || self.is_changing(cx) {
            return Ok(());
        }
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        match offset {
            CTRLB => self.ctrlb = value & 0b11,
            CTRLC => self.ctrlc = value & (CMPDSEL | CMPCSEL | FIFTY | AUPDATE | CMPOVR),
            CTRLD => self.ctrld = value,
            EVCTRLA | EVCTRLB => {
                if value & CFG == CFG {
                    return undefined("a reserved event configuration (TCD.EVCTRLx.CFG)");
                }
                self.evctrl[(offset - EVCTRLA) as usize] = value & (CFG | EDGE | ACTION | TRIGEI);
            }
            FAULTCTRL => self.faultctrl = value,
            _ => {
                let mode = value & 0b1111;
                if Action::of(mode).is_none() {
                    return undefined("a reserved input mode (TCD.INPUTCTRLx.INPUTMODE)");
                }
                self.inputctrl[(offset - INPUTCTRLA) as usize] = mode;
            }
        }
        Ok(())
    }

    /// Read a byte of the capture registers.
    fn capture_read(&mut self, offset: u32) -> u8 {
        let (input, is_high) = ((offset / 2) as usize, offset & 1 != 0);
        if is_high {
            self.unread[input] = false;
        }
        self.temp.read(self.captures[input], is_high)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.advance(cx);
        let value = match addr - self.base {
            CTRLA => self.ctrla,
            CTRLB => self.ctrlb,
            CTRLC => self.ctrlc,
            CTRLD => self.ctrld,
            // The strobes clear themselves.
            CTRLE => 0,
            offset @ EVCTRLA..=EVCTRLB => self.evctrl[(offset - EVCTRLA) as usize],
            INTCTRL => self.intctrl,
            INTFLAGS => self.intflags,
            STATUS => self.status,
            offset @ INPUTCTRLA..=INPUTCTRLB => self.inputctrl[(offset - INPUTCTRLA) as usize],
            FAULTCTRL => self.faultctrl,
            DLYCTRL => self.dlyctrl,
            DLYVAL => self.dlyval,
            DITCTRL => self.ditctrl,
            DITVAL => self.ditval,
            DBGCTRL => self.dbgctrl,
            offset @ CAPTUREA..=CAPTUREB_HIGH => self.capture_read(offset - CAPTUREA),
            offset @ CMPASET..=CMPBCLR_HIGH => {
                let at = offset - CMPASET;
                self.temp.read(self.compares[(at / 2) as usize], at & 1 != 0)
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.advance(cx);
        let value = value as u8;
        let offset = addr - self.base;
        if matches!(offset, DLYCTRL | DLYVAL | DITCTRL | DITVAL) {
            self.check_buffer(cx);
        }
        match offset {
            CTRLA => self.control_write(value, cx)?,
            CTRLE => self.command(value, cx),
            CTRLB..=CTRLD | EVCTRLA..=EVCTRLB | INPUTCTRLA..=FAULTCTRL => {
                self.static_write(offset, value, cx)?;
            }
            INTCTRL => self.intctrl = value & (TRIG | OVF),
            INTFLAGS => self.intflags &= !value,
            STATUS => self.status &= !(value & PWMACT),
            DLYCTRL => {
                if value & DLYSEL == 3 {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved use of the delay (TCD.DLYCTRL.DLYSEL)",
                    });
                }
                self.dlyctrl = value & 0b11_1111;
            }
            DLYVAL => self.dlyval = value,
            DITCTRL => self.ditctrl = value & 0b11,
            DITVAL => self.ditval = value & 0b1111,
            DBGCTRL => self.dbgctrl = value & 0b101,
            // Read-only.
            CAPTUREA..=CAPTUREB_HIGH => {}
            CMPASET..=CMPBCLR_HIGH => self.compare_write(offset - CMPASET, value, cx),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.intflags & self.intctrl;
        let overflows = requested & OVF != 0 && cycle > self.raised[0];
        let triggers = requested & TRIG != 0 && cycle > self.raised[1];
        u64::from(overflows) << self.interrupts.overflow
            | u64::from(triggers) << self.interrupts.trigger
    }

    /// Which of its events a channel has, or which waveforms the CCL has.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        match signal.number {
            USED => self.wires.generators.use_only(signal),
            HEARD => self.wires.waveforms.use_only(signal),
            _ => {}
        }
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.advance(cx);
        if mode.is_some() {
            (self.asleep, self.slept) = (true, cx.cycle);
            Self::clock_release(cx);
        } else if std::mem::take(&mut self.asleep) {
            // It goes on where it stopped.
            let is_on = self.counter.is_some() || !self.requests.is_empty();
            let starts = if is_on { self.clock_request(cx) } else { 0 };
            let stood = cx.cycle - self.slept + starts;
            self.ticked += stood;
            let requests = self.requests.iter_mut().map(|(at, _)| at);
            for at in requests.chain(self.reports.iter_mut().map(|(at, _)| at)) {
                *at += stood;
            }
        }
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        Self::clock_release(cx);
        self.wires.generators.drive(0, cx);
        self.wires.waveforms.drive(0, cx);
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
