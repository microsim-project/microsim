//! The low-power timer, LPTIM: PY32F030 Reference Manual V1.6 chapter 21.
//!
//! A 16-bit counter with a prescaler, which counts once from 0 to LPTIM_ARR and
//! requests an interrupt there. It has no output, compare register or external
//! trigger.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which catch the counter up before every access, and
//! the function wakes at each event.
//!
//! # Timing model
//!
//! RCC_CCIPR's LPTIMSEL selects the kernel clock: PCLK, the LSI or the LSE
//! (section 8.6.17). RCC keeps it as it is while the LPTIM is enabled. The
//! counter clock is the kernel clock divided by PRESC. The LPTIM is enabled two
//! counter clocks after ENABLE is set (section 21.3.7).
//!
//! A write of LPTIM_ARR and a start take "a certain delay" to reach the
//! kernel (section 21.3.6). In the model that is three kernel cycles, as on
//! the STM32G0, and not before the LPTIM is enabled. No flag shows it, but
//! SNGSTRT reads as 1 until the start arrives.
//!
//! A start sets the counter to 0. It steps once each counter clock, and when
//! it reaches LPTIM_ARR it sets ARRM and stops there, until the next start. A
//! start while it counts does nothing (section 21.3.5). With PRELOAD, an
//! LPTIM_ARR that arrives while the counter runs takes effect when it stops
//! (section 21.3.6). RSTARE makes each read of LPTIM_CNT reset the counter.
//! Clearing ENABLE stops the counter and sets it to 0.
//!
//! ARRM requests the interrupt from the cycle after it rises while ARRMIE is
//! set. An ARRMIE set while ARRM is already set does not request it until ARRM
//! rises again (section 21.5).
// TODO: measure on hardware: the delay of LPTIM_ARR and of a start, what
// LPTIM_CNT reads after the counter has stopped and after ENABLE is cleared,
// and whether a reset by RSTARE restarts the prescaler, as the model has it.
//!
//! In Stop mode the LPTIM runs on from the LSI or the LSE, and its interrupt
//! wakes the chip through EXTI's line 29 (section 21.4). It refuses Stop mode
//! while it counts PCLK, which stops, while its interrupt is pending, which
//! keeps the chip out of it (table 6-5), and with line 29 masked while the
//! interrupt is to come.
//!
//! RCC may stop PCLK under the LPTIM. While it counts PCLK, or something is on
//! its way to the kernel, it stands still until the clock is back, which is a
//! finding, and then goes on where it was. That is a fault with ENABLE set on
//! the LSI or the LSE, or with an APB prescaler above 1, as PCLK need not have
//! an edge where the LPTIM goes on.
// TODO: check on hardware whether LPTIMEN stops the LSI and the LSE for the
// LPTIM too. The manual says so only of the comparators' enable bits.
//!
//! The PY32F002B has ARROK besides, which rises as a write of LPTIM_ARR arrives
//! and can request the interrupt as ARRM does (PY32F002B Reference Manual V1.0
//! sections 17.6.1 to 17.6.3).
// TODO: check on hardware when ARROK rises, and whether it does without a start.
//!
//! The PY32F002B and the PY32F002B-C have two more bits in LPTIM_CR
//! (PY32F002B-C Reference Manual V1.0 sections 17.3.4, 17.3.7 and 17.6.5):
//!
//! - CNTSTRT starts the counter in continuous mode, in which it goes on from 0
//!   a counter clock after it was at LPTIM_ARR. Set while the counter counts
//!   once, it has it go on in the same way. SNGSTRT set in continuous mode has
//!   the counter stop at the next LPTIM_ARR. With PRELOAD, an LPTIM_ARR that
//!   has arrived takes effect as the counter goes to 0.
//! - COUNTRST sets the counter to 0 three kernel cycles later, and reads as 1
//!   until then. Setting it again before is a fault.
//!
//! The manual of the PY32F002B has bits 2 and 3 as reserved, but Puya's header
//! for it, `py32f002bx5.h`, has both, and Puya's examples start the counter
//! with CNTSTRT. The model has them do there what they do on the PY32F002B-C.
//!
//! On the PY32F002B-C alone, a kernel clock of PCLK needs a prescaler of 2 or
//! more, so enabling the LPTIM with 1 is a fault (section 17.3.3).
//!
//! Setting CNTSTRT and SNGSTRT at once is a fault, and so is an LPTIM_ARR that
//! arrives without PRELOAD while the counter is at the last one.
// TODO: check on hardware that CNTSTRT and COUNTRST work on the PY32F002B, that
// the counter is at LPTIM_ARR for a whole counter clock, as "restart as soon as
// it reaches ARR" could also mean that it is not, and whether COUNTRST restarts
// the prescaler, as the model has it.
//!
//! What Puya's application note AN1065 V1.6 section 16 warns of is a finding,
//! an [`Erratum`](microsim_core::FindingKind::Erratum). The model then goes on
//! as the manual says. The note is not about the PY32F002B.
//!
//! - enabling the LPTIM on PCLK with a prescaler of 1, which "may run
//!   abnormally"
//! - enabling it on the LSE if the HSE was off when the LSE was switched on,
//!   but not on the parts marked "-E"
//! - two reads of LPTIM_CNT with RSTARE set less than four LSI cycles apart
//! - Stop mode while the LPTIM counts, with ARRM set or less than four LSI
//!   cycles after ARRMCF cleared it
// TODO: check on hardware what goes wrong in each. The note also asks for four
// LSI cycles around a change of LPTIM_ARR, without saying from when to when. Its
// examples wait between clearing ENABLE and setting it again, and go into Stop
// mode right after LPTIM_ARR and SNGSTRT. The model asks only that a write has
// arrived before the next.
//!
//! The PY32F040 has ARROK, CNTSTRT and COUNTRST too (PY32F040 Reference Manual
//! V0.2 sections 24.6.1 and 24.6.5). Its own findings are those of application
//! note AN1034E V1.7 section 10: the first and the third above, and Stop mode
//! while the LPTIM counts:
//!
//! - in continuous mode with ARRM set, or less than an LSI cycle times the
//!   prescaler after ARRMCF cleared it. From version C on (see
//!   [`crate::Config::revision`]), one LSI cycle is enough.
//! - in single mode less than four LSI cycles after the last count ended, which
//!   woke the chip
// The note's four cycles around a change of LPTIM_ARR are as vague as AN1065's.
//!
//! The PY32F040-E's is the PY32F040's, but is enabled three counter clocks
//! after ENABLE is set (PY32F040-E Reference Manual V0.2 section 25.3.7).
//! AN1034E is not about it.
//!
//! The PY32F031's has the registers of the PY32F040's (PY32F031 Reference
//! Manual V0.6 section 23.6). Its findings are those of application note AN1038
//! V1.6 section 13, which are the first and the third of AN1065's, and Stop
//! mode while the LPTIM counts with ARRM set, or less than an LSI cycle after
//! ARRMCF cleared it in continuous mode, or four in single mode.
// The note's four cycles, times the prescaler in continuous mode, for a change
// of LPTIM_ARR are as vague as AN1065's.
//!
//! The PY32F032's has the registers and the delay of the PY32F040-E's
//! (PY32F032 Reference Manual (Chinese) V0.3 sections 22.3.3.4 and 22.4), and
//! line 27 of EXTI (section 12.2.7). No application note warns of it.
//!
//! The PY32L090's are in [`l090`].
//!
//! With the LSI or the LSE, LPTIM_CNT "may return unreliable values", and
//! firmware is to read it until two reads agree (section 21.6.7). The model
//! always reads the count.
//!
//! Not modelled, and a fault: a write of LPTIM_ARR before the last one has
//! arrived, or of a value that the counter has passed, clearing ENABLE before
//! one arrives, a write of LPTIM_ARR or SNGSTRT while ENABLE is clear, changes
//! of LPTIM_CFGR and LPTIM_IER while it is set, a kernel clock that does not
//! run, accesses narrower than a word, and reserved bits.

pub mod l090;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::exti::DirectLine;
use microsim_stm32::gate::{self, Gate, Hold};
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use crate::Description;
use crate::kernel::Kernel;
use crate::rcc::{LPTIM_LSE, LPTIM_LSI, LPTIMSEL};

pub mod reg {
    pub const ISR: u32 = 0x00;
    pub const ICR: u32 = 0x04;
    pub const IER: u32 = 0x08;
    pub const CFGR: u32 = 0x0C;
    pub const CR: u32 = 0x10;
    pub const ARR: u32 = 0x18;
    pub const CNT: u32 = 0x1C;
}

/// ARRM, ARRMCF and ARRMIE (sections 21.6.1 to 21.6.3).
pub const ARRM: u32 = 1 << 1;
/// ARROK, ARROKCF and ARROKIE, which the PY32F030 does not have.
pub const ARROK: u32 = 1 << 4;

// LPTIM_CFGR, section 21.6.4.
pub const PRESC: u32 = 0b111 << 9;
pub const PRELOAD: u32 = 1 << 22;

// LPTIM_CR, section 21.6.5.
pub const ENABLE: u32 = 1 << 0;
pub const SNGSTRT: u32 = 1 << 1;
/// Not on the PY32F030, as COUNTRST is not.
pub const CNTSTRT: u32 = 1 << 2;
pub const COUNTRST: u32 = 1 << 3;
pub const RSTARE: u32 = 1 << 4;

/// The kernel cycles that a write of LPTIM_ARR and a start take to arrive.
const DELAY: u64 = 3;

/// The LSI cycles that the application notes have firmware wait.
const SETTLE: u64 = 4;

/// The registers of the LPTIM, with the reset values of section 21.6.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "CFGR", offset: reg::CFGR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(1) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
];

/// The application note of Puya's whose warnings are findings.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Note {
    None,
    /// AN1065 V1.6 section 16.
    An1065,
    /// AN1034E V1.7 section 10, before version C.
    An1034,
    /// The same, from version C on.
    An1034C,
    /// AN1038 V1.6 section 13.
    An1038,
}

/// What sets one chip's LPTIM apart.
#[derive(Clone, Copy)]
struct Traits {
    /// The flags of LPTIM_ISR.
    flags: u32,
    /// The bits of LPTIM_CR.
    cr: u32,
    /// The application note about the chip.
    note: Note,
    /// The least prescaler with PCLK as the kernel clock.
    least_on_pclk: u64,
    /// The counter clocks from ENABLE until the LPTIM is enabled.
    enabled_after: u64,
    /// The LPTIM's line in EXTI.
    line: u32,
}

const F030: Traits = Traits {
    flags: ARRM,
    cr: ENABLE | SNGSTRT | RSTARE,
    note: Note::An1065,
    least_on_pclk: 1,
    enabled_after: 2,
    // Section 12.2.6.
    line: 29,
};

///
/// CNTSTRT and COUNTRST are Puya's header's. The manual does not have them.
const F002B: Traits =
    Traits { flags: ARRM | ARROK, cr: F030.cr | CNTSTRT | COUNTRST, note: Note::None, ..F030 };

/// PY32F002B-C Reference Manual V1.0 sections 17.3.3 and 17.6.5.
const F002B_C: Traits = Traits { least_on_pclk: 2, ..F002B };

/// PY32F040 Reference Manual V0.2 section 24.6.
const F040: Traits = Traits { note: Note::An1034, ..F002B };
const F040_C: Traits = Traits { note: Note::An1034C, ..F040 };

/// PY32F031 Reference Manual V0.6 sections 23.3.7 and 23.6.
const F031: Traits = Traits { note: Note::An1038, ..F040 };

/// PY32F040-E Reference Manual V0.2 sections 25.3.7 and 25.6.
const F040_E: Traits = Traits { note: Note::None, enabled_after: 3, ..F040 };

/// PY32F032 Reference Manual (Chinese) V0.3 sections 12.2.7, 22.3.3.4 and 22.4.
const F032: Traits = Traits { line: 27, ..F040_E };

/// Add the LPTIM.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, F030, cx);
}

/// Add the PY32F002B's LPTIM.
pub fn f002b_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, F002B, cx);
}

/// Add the PY32F002B-C's LPTIM, which has a rule for its prescaler.
pub fn f002b_c_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, F002B_C, cx);
}

/// Add the PY32F031's LPTIM.
pub fn f031_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, F031, cx);
}

/// Add the PY32F032's LPTIM.
pub fn f032_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, F032, cx);
}

/// Add the PY32F040's LPTIM.
pub fn f040_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, if cx.is_revision(&["C"]) { F040_C } else { F040 }, cx);
}

/// Add the PY32F040-E's LPTIM.
pub fn f040_e_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, F040_E, cx);
}

fn add_with(description: &PeripheralDescription, traits: Traits, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the LPTIM has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        line: DirectLine::new(traits.line),
        traits,
        arrm: Flag::default(),
        arrok: Flag::default(),
        cfgr: 0,
        rstare: false,
        enabled: None,
        arr: 1,
        written: 1,
        pending: None,
        preload: None,
        start: None,
        continue_at: None,
        reset: None,
        continuous: false,
        counter: Counter::Stopped(0),
        read_at: None,
        cleared_at: None,
        matched_at: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up, again at each event, after a write, and when the chip's clock
/// changes, which moves the cycle at which an edge of the LSI falls.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            if let Err(fault) = regs.sync(bus) {
                bus.fault(fault);
                return None;
            }
            regs.line.follow(regs.interrupts(bus.cycle) != 0, bus);
            regs.tell_gate(bus);
            regs.next_wake(bus)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// The LPTIM's kernel, while ENABLE is set.
#[derive(Clone, Copy)]
struct Enabled {
    kernel: Kernel,
    /// The kernel edge from which the LPTIM is enabled.
    from: u64,
}

/// A flag of LPTIM_ISR, and its enable in LPTIM_IER.
#[derive(Clone, Copy, Default)]
struct Flag {
    set: bool,
    enabled: bool,
    /// It was set before its enable, and requests nothing until it rises again.
    muted: bool,
    /// The HCLK cycle at which it last rose.
    raised_at: u64,
}

impl Flag {
    fn raise(&mut self, cycle: u64) {
        (self.set, self.muted, self.raised_at) = (true, false, cycle);
    }

    fn enable(&mut self, on: bool) {
        self.muted = on && (self.muted || !self.enabled && self.set);
        self.enabled = on;
    }

    /// Whether it requests the interrupt at `cycle`.
    fn requests(&self, cycle: u64) -> bool {
        self.set && self.enabled && !self.muted && self.raised_at < cycle
    }
}

/// The counter.
#[derive(Clone, Copy)]
enum Counter {
    Stopped(u16),
    /// The kernel edge at which it was 0.
    Running(u64),
    /// At LPTIM_ARR in continuous mode: the kernel edge at which it goes to 0.
    Full(u64),
}

/// What happens next. Of those at one edge, the first happens first.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Event {
    ArrArrives,
    Reset,
    Restart,
    Start,
    Continue,
    Match,
}

/// The registers and the counter. Edges are the kernel clock's.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// The line in EXTI that the interrupt request is on.
    line: DirectLine,
    traits: Traits,
    arrm: Flag,
    arrok: Flag,
    cfgr: u32,
    rstare: bool,
    enabled: Option<Enabled>,
    /// The value the counter counts to.
    arr: u16,
    /// What was last written, for reading back.
    written: u16,
    /// A write of LPTIM_ARR on its way: the edge at which it arrives.
    pending: Option<u64>,
    /// A value that has arrived with PRELOAD, for when the counter stops.
    preload: Option<u16>,
    /// A start on its way: the edge at which it arrives.
    start: Option<u64>,
    /// The same of a start in continuous mode, and of COUNTRST.
    continue_at: Option<u64>,
    reset: Option<u64>,
    /// The counter goes on after LPTIM_ARR.
    continuous: bool,
    counter: Counter,
    /// When LPTIM_CNT was last read with RSTARE set.
    read_at: Option<Time>,
    /// When ARRMCF last cleared ARRM.
    cleared_at: Option<Time>,
    /// When LPTIM_CNT was last at LPTIM_ARR.
    matched_at: Option<Time>,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// Kernel edges per counter clock (section 21.3.4).
    fn prescaler(&self) -> u64 {
        1 << ((self.cfgr & PRESC) >> 9)
    }

    /// The counter at kernel edge `edge`, at or after the last event.
    fn count_at(&self, edge: Option<u64>) -> u16 {
        match (self.counter, edge) {
            (Counter::Stopped(count), _) => count,
            (Counter::Running(origin), Some(edge)) => ((edge - origin) / self.prescaler()) as u16,
            (Counter::Full(_), _) => self.arr,
            (Counter::Running(_), None) => unreachable!("the counter runs from an edge"),
        }
    }

    /// The edge at which something sent to the kernel now arrives.
    fn arrival(&self, enabled: Enabled, cx: &BusCx) -> u64 {
        // From the clock's edge before the write, or from that at which the
        // LPTIM is enabled.
        enabled.kernel.after(DELAY, cx).max(enabled.from + DELAY)
    }

    /// The next event, and its edge.
    fn next_event(&self) -> Option<(u64, Event)> {
        let matches = match self.counter {
            Counter::Running(origin) => Some(origin + u64::from(self.arr) * self.prescaler()),
            Counter::Stopped(_) | Counter::Full(_) => None,
        };
        let restarts = match self.counter {
            Counter::Full(at) => Some(at),
            Counter::Stopped(_) | Counter::Running(_) => None,
        };
        let events = [
            self.pending.map(|at| (at, Event::ArrArrives)),
            self.reset.map(|at| (at, Event::Reset)),
            restarts.map(|at| (at, Event::Restart)),
            self.start.map(|at| (at, Event::Start)),
            self.continue_at.map(|at| (at, Event::Continue)),
            matches.map(|at| (at, Event::Match)),
        ];
        events.into_iter().flatten().min()
    }

    /// Catch up with every event by the cycle being processed.
    fn sync(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Some(Enabled { kernel, .. }) = self.enabled else { return Ok(()) };
        let Some(now) = kernel.now(cx) else { return Ok(()) };
        while let Some((at, event)) = self.next_event()
            && at <= now
        {
            match event {
                Event::ArrArrives => {
                    self.pending = None;
                    if self.traits.flags & ARROK != 0 {
                        self.arrok.raise(kernel.cycle_of(at, cx));
                    }
                    self.arr_take(at)?;
                }
                Event::Reset => {
                    self.reset = None;
                    self.counter = match self.counter {
                        Counter::Stopped(_) => Counter::Stopped(0),
                        Counter::Running(_) => Counter::Running(at),
                        Counter::Full(_) => self.restart(at),
                    };
                }
                Event::Restart => self.counter = self.restart(at),
                Event::Start | Event::Continue => {
                    let of =
                        if event == Event::Start { &mut self.start } else { &mut self.continue_at };
                    *of = None;
                    self.continuous = event == Event::Continue;
                    if matches!(self.counter, Counter::Stopped(_)) {
                        self.counter = Counter::Running(at);
                    }
                }
                Event::Match => {
                    self.arrm.raise(kernel.cycle_of(at, cx));
                    self.matched_at = Some(cx.time());
                    if self.continuous {
                        self.counter = Counter::Full(at + self.prescaler());
                    } else {
                        self.counter = Counter::Stopped(self.arr);
                        self.arr = self.preload.take().unwrap_or(self.arr);
                    }
                }
            }
        }
        Ok(())
    }

    /// Take the LPTIM_ARR that has arrived at kernel edge `at`.
    fn arr_take(&mut self, at: u64) -> Result<(), PeripheralFault> {
        match self.counter {
            Counter::Stopped(_) => self.arr = self.written,
            _ if self.cfgr & PRELOAD != 0 => self.preload = Some(self.written),
            Counter::Full(_) => {
                return refused("an LPTIM_ARR while LPTIM_CNT is at the last, without PRELOAD");
            }
            Counter::Running(_) if self.written <= self.count_at(Some(at)) => {
                return refused("an LPTIM_ARR that LPTIM_CNT has passed, without PRELOAD");
            }
            Counter::Running(_) => self.arr = self.written,
        }
        Ok(())
    }

    /// The counter as it goes from LPTIM_ARR to 0 at kernel edge `at`, which
    /// ends the period.
    fn restart(&mut self, at: u64) -> Counter {
        self.arr = self.preload.take().unwrap_or(self.arr);
        Counter::Running(at)
    }

    /// Tell the gate what closing it does to the LPTIM from now on.
    fn tell_gate(&self, cx: &mut BusCx) {
        let hold = match self.enabled.map(|enabled| enabled.kernel) {
            None => Hold::Idle,
            Some(Kernel::Lsi | Kernel::Lse) => Hold::Unstoppable(
                "stopping the clock of an LPTIM that is on, on the LSI or the LSE",
            ),
            Some(Kernel::Pclk { divider: 2.., .. }) => Hold::Unstoppable(
                "stopping the clock of an LPTIM that is on, with an APB prescaler above 1",
            ),
            Some(Kernel::Pclk { .. }) if self.next_event().is_none() => Hold::Idle,
            Some(Kernel::Pclk { .. }) => Hold::Working("an LPTIM"),
        };
        gate::hold_tell(self.gate, hold, cx);
    }

    /// When to wake next: at the next event, and at the cycle after a flag
    /// rose, when it requests the interrupt.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let event = self.next_event().zip(self.enabled);
        let event = event.map(|((edge, _), enabled)| enabled.kernel.cycle_of(edge, cx));
        let raised = [self.arrm, self.arrok].into_iter().filter(|flag| flag.set);
        let requests = raised.map(|flag| flag.raised_at + 1).filter(|&cycle| cycle > cx.cycle);
        event.into_iter().chain(requests).min()
    }

    /// Refuse Stop mode if it stops the counter, or if the interrupt could not
    /// wake the chip.
    fn stop(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.sync(cx)?;
        if self.arrm.set && self.arrm.enabled {
            return refused("Stop mode with ARRM and ARRMIE set, which keeps the chip out of it");
        }
        if self.arrok.set && self.arrok.enabled {
            return refused("Stop mode with ARROK and ARROKIE set, which keeps the chip out of it");
        }
        let Some((enabled, _)) = self.enabled.zip(self.next_event()) else { return Ok(()) };
        if matches!(enabled.kernel, Kernel::Pclk { .. }) {
            return refused("Stop mode while the LPTIM counts PCLK, which it stops");
        }
        if matches!(enabled.kernel, Kernel::Lsi) && cx.shared::<Shared>().deep_stop {
            return refused("Deep_stop mode while the LPTIM counts the LSI");
        }
        let to_come = self.arrm.enabled || self.arrok.enabled && self.pending.is_some();
        if to_come && !self.line.wakes(cx) {
            return refused(
                "Stop mode with the LPTIM's interrupt on and its line of EXTI masked in EXTI_IMR and EXTI_EMR, so \
                 that it does not wake the chip",
            );
        }
        if let Some(by) = self.stops_too_soon(cx) {
            cx.report(Finding::erratum(cx.time(), by));
        }
        Ok(())
    }

    /// What the application note rules out of entering Stop mode now, while the
    /// LPTIM counts.
    fn stops_too_soon(&self, cx: &BusCx) -> Option<&'static str> {
        let uncleared = |cycles| self.arrm.set || Regs::is_recent(self.cleared_at, cycles, cx);
        let continuous = self.continuous || self.continue_at.is_some();
        match self.traits.note {
            Note::An1065 | Note::An1038 if !continuous && uncleared(SETTLE) => {
                Some("Stop mode without ARRM cleared for 4 LSI cycles (LPTIM_ICR ARRMCF)")
            }
            Note::An1034 if continuous && uncleared(self.prescaler()) => Some(
                "Stop mode with the LPTIM in continuous mode, without ARRM cleared for as many \
                 LSI cycles as its prescaler divides by (LPTIM_ICR ARRMCF)",
            ),
            Note::An1034C | Note::An1038 if continuous && uncleared(1) => Some(
                "Stop mode with the LPTIM in continuous mode, without ARRM cleared for an LSI \
                 cycle (LPTIM_ICR ARRMCF)",
            ),
            Note::An1034 | Note::An1034C
                if !continuous && Regs::is_recent(self.matched_at, SETTLE, cx) =>
            {
                Some("Stop mode less than 4 LSI cycles after the LPTIM's last single count")
            }
            _ => None,
        }
    }

    /// Whether `time` is less than `cycles` of the LSI ago.
    fn is_recent(time: Option<Time>, cycles: u64, cx: &BusCx) -> bool {
        let settle = Time::from_ps(cycles * 1_000_000_000_000 / cx.shared::<Shared>().lsi.hz());
        time.is_some_and(|time| cx.time() < time + settle)
    }

    /// Report what the application note rules out of the `kernel` clock that
    /// the LPTIM is enabled on.
    fn kernel_check(&self, kernel: Kernel, cx: &mut BusCx) {
        let by = match kernel {
            Kernel::Pclk { .. } if self.traits.note != Note::None && self.prescaler() == 1 => {
                "enabling the LPTIM on PCLK with a prescaler of 1"
            }
            Kernel::Lse
                if self.traits.note == Note::An1065 && cx.shared::<Shared>().lse_without_hse =>
            {
                "enabling the LPTIM on the LSE, switched on while the HSE was off"
            }
            _ => return,
        };
        cx.report(Finding::erratum(cx.time(), by));
    }

    // ---- registers ----

    /// The kernel clock that RCC_CCIPR selects, from the cycle being
    /// processed. Section 8.6.17: "10: No clock".
    fn kernel(cx: &BusCx) -> Result<Kernel, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let kernel = match shared.ccipr & LPTIMSEL {
            0 => Kernel::pclk(cx),
            LPTIM_LSI => Kernel::Lsi,
            LPTIM_LSE => Kernel::Lse,
            _ => return refused("enabling the LPTIM with no clock (RCC_CCIPR LPTIMSEL = 10)"),
        };
        if !kernel.is_running(cx) {
            return refused("enabling the LPTIM while the oscillator that clocks it is off");
        }
        Ok(kernel)
    }

    fn cr(&self) -> u32 {
        let bit = |on: bool, bit: u32| if on { bit } else { 0 };
        bit(self.enabled.is_some(), ENABLE)
            | bit(self.start.is_some(), SNGSTRT)
            | bit(self.continue_at.is_some(), CNTSTRT)
            | bit(self.reset.is_some(), COUNTRST)
            | bit(self.rstare, RSTARE)
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !self.traits.cr != 0 {
            return refused("a reserved bit of LPTIM_CR");
        }
        // What a read-modify-write writes back is not set again.
        let starts = value & !self.cr() & (SNGSTRT | CNTSTRT);
        if starts == SNGSTRT | CNTSTRT {
            return refused("setting SNGSTRT and CNTSTRT of LPTIM_CR at once");
        }
        if value & COUNTRST != 0 && self.reset.is_some() {
            // PY32F002B-C Reference Manual V1.0 section 17.6.5: "COUNTRST must
            // never be set to '1' by software before it is already cleared".
            return refused("setting LPTIM_CR's COUNTRST before the last reset has arrived");
        }
        match (self.enabled, value & ENABLE != 0) {
            // Section 21.6.5: SNGSTRT "can only be set when LPTIM is enabled".
            (None, _) if value & SNGSTRT != 0 => {
                return refused("setting LPTIM_CR's SNGSTRT while ENABLE is clear");
            }
            (None, _) if value & CNTSTRT != 0 => {
                return refused("setting LPTIM_CR's CNTSTRT while ENABLE is clear");
            }
            // The kernel does not run, so the reset would never arrive.
            (None, _) if value & COUNTRST != 0 => {
                return refused("setting LPTIM_CR's COUNTRST while ENABLE is clear");
            }
            (None, false) => {}
            (None, true) => {
                let kernel = Regs::kernel(cx)?;
                let on_pclk = matches!(kernel, Kernel::Pclk { .. });
                if on_pclk && self.prescaler() < self.traits.least_on_pclk {
                    return refused("enabling the LPTIM on PCLK with a prescaler of 1");
                }
                self.kernel_check(kernel, cx);
                let from = kernel.after(self.traits.enabled_after * self.prescaler(), cx);
                self.enabled = Some(Enabled { kernel, from });
                kernel.hold(true, cx);
            }
            (Some(Enabled { kernel, .. }), false) => {
                if self.pending.is_some() {
                    return refused("clearing ENABLE before a write of LPTIM_ARR has arrived");
                }
                self.arr = self.preload.take().unwrap_or(self.arr);
                (self.enabled, self.start) = (None, None);
                (self.continue_at, self.reset, self.continuous) = (None, None, false);
                self.counter = Counter::Stopped(0);
                kernel.hold(false, cx);
            }
            (Some(enabled), true) => {
                let arrival = Some(self.arrival(enabled, cx));
                // One that would change nothing does not show in LPTIM_CR.
                let counts = !matches!(self.counter, Counter::Stopped(_));
                let once = counts && !self.continuous && self.continue_at.is_none();
                if value & SNGSTRT != 0 && !once && self.start.is_none() {
                    self.start = arrival;
                }
                if value & CNTSTRT != 0 && self.continue_at.is_none() {
                    self.continue_at = arrival;
                }
                if value & COUNTRST != 0 {
                    self.reset = arrival;
                }
            }
        }
        self.rstare = value & RSTARE != 0;
        Ok(())
    }

    fn arr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Ok(value) = u16::try_from(value) else {
            return refused("a reserved bit of LPTIM_ARR");
        };
        // Section 21.6.6: "This register can only be updated when LPTIM is
        // enabled".
        let Some(enabled) = self.enabled else {
            return refused("writing LPTIM_ARR while ENABLE is clear");
        };
        if self.pending.is_some() {
            // Section 21.3.6: "During this delay period, any additional writes
            // to these registers must be avoided."
            return refused("writing LPTIM_ARR before the last write to it has arrived");
        }
        self.written = value;
        self.pending = Some(self.arrival(enabled, cx));
        Ok(())
    }

    /// LPTIM_CNT, which a read resets with RSTARE (section 21.3.8).
    fn cnt_read(&mut self, cx: &mut BusCx) -> u32 {
        let now = self.enabled.and_then(|enabled| enabled.kernel.now(cx));
        let count = self.count_at(now);
        if self.rstare {
            if self.traits.note != Note::None && Regs::is_recent(self.read_at, SETTLE, cx) {
                let by = "reads of LPTIM_CNT with RSTARE less than 4 LSI cycles apart";
                cx.report(Finding::erratum(cx.time(), by));
            }
            self.read_at = Some(cx.time());
            self.counter = match (self.counter, now) {
                (Counter::Running(_), Some(now)) => Counter::Running(now),
                (Counter::Full(_), Some(now)) => self.restart(now),
                _ => Counter::Stopped(0),
            };
        }
        u32::from(count)
    }

    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the LPTIM with its clock disabled in RCC_APBENR1");
        }
        if size != Size::Word {
            return refused("an access to the LPTIM narrower than a word");
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx)?;
        let bit = |on: bool, bit: u32| if on { bit } else { 0 };
        Ok(match addr - self.base {
            reg::ISR => bit(self.arrm.set, ARRM) | bit(self.arrok.set, ARROK),
            // Write-only.
            reg::ICR => 0,
            reg::IER => bit(self.arrm.enabled, ARRM) | bit(self.arrok.enabled, ARROK),
            reg::CFGR => self.cfgr,
            reg::CR => self.cr(),
            reg::ARR => u32::from(self.written),
            reg::CNT => self.cnt_read(cx),
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx)?;
        match addr - self.base {
            // Read-only.
            reg::ISR | reg::CNT => {}
            reg::ICR if value & !self.traits.flags != 0 => {
                return refused("a reserved bit of LPTIM_ICR");
            }
            reg::ICR => {
                if value & ARRM != 0 && self.arrm.set {
                    self.arrm.set = false;
                    self.cleared_at = Some(cx.time());
                }
                if value & ARROK != 0 {
                    self.arrok.set = false;
                }
            }
            reg::IER if value & !self.traits.flags != 0 => {
                return refused("a reserved bit of LPTIM_IER");
            }
            reg::IER => {
                let [arrm, arrok] = [ARRM, ARROK].map(|bit| value & bit != 0);
                // Section 21.3.7.
                let changed = (arrm, arrok) != (self.arrm.enabled, self.arrok.enabled);
                if self.enabled.is_some() && changed {
                    return refused("changing LPTIM_IER while ENABLE is set");
                }
                self.arrm.enable(arrm);
                self.arrok.enable(arrok);
            }
            reg::CFGR if value & !(PRESC | PRELOAD) != 0 => {
                return refused("a reserved bit of LPTIM_CFGR");
            }
            reg::CFGR => {
                // Section 21.3.7.
                if self.enabled.is_some() && value != self.cfgr {
                    return refused("changing LPTIM_CFGR while ENABLE is set");
                }
                self.cfgr = value;
            }
            reg::CR => self.cr_write(value, cx)?,
            reg::ARR => self.arr_write(value, cx)?,
            offset => return Err(self.names.no_model(offset)),
        }
        self.tell_gate(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.arrm.requests(cycle) || self.arrok.requests(cycle);
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() {
            self.stop(cx)?;
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some(enabled) = self.enabled {
            enabled.kernel.hold(false, cx);
        }
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
