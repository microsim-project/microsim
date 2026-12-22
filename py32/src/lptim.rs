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
// TODO: check on hardware: what goes wrong without the wait of four LSI cycles
// that Puya's application note AN1065 V1.6 asks for after ARRMCF, before each
// Stop mode. Its examples wait after clearing ENABLE, and go into Stop mode
// right after SNGSTRT. The model does not check.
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

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_stm32::gate::Gate;
use microsim_stm32::oscillator::Oscillator;
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use crate::Description;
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

// LPTIM_CFGR, section 21.6.4.
pub const PRESC: u32 = 0b111 << 9;
pub const PRELOAD: u32 = 1 << 22;

// LPTIM_CR, section 21.6.5.
pub const ENABLE: u32 = 1 << 0;
pub const SNGSTRT: u32 = 1 << 1;
pub const RSTARE: u32 = 1 << 4;

/// The LPTIM's line in EXTI, by its bit in EXTI_IMR (section 12.3.8).
const EXTI_LINE: u32 = 1 << 29;

/// The kernel cycles that a write of LPTIM_ARR and a start take to arrive.
const DELAY: u64 = 3;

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

/// Add the LPTIM.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the LPTIM has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        arrm: false,
        arrmie: false,
        muted: false,
        raised_at: 0,
        cfgr: 0,
        rstare: false,
        enabled: None,
        arr: 1,
        written: 1,
        pending: None,
        preload: None,
        start: None,
        counter: Counter::Stopped(0),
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
            regs.next_wake(bus)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// The kernel clock, whose edges count what happens.
#[derive(Clone, Copy)]
enum Kernel {
    /// PCLK: its edge 0 at an HCLK cycle, and the HCLK cycles between two.
    Pclk {
        from: u64,
        divider: u64,
    },
    Lsi,
    Lse,
}

impl Kernel {
    fn oscillator<'a>(self, cx: &'a BusCx) -> Option<&'a Oscillator> {
        let shared = cx.shared::<Shared>();
        match self {
            Kernel::Pclk { .. } => None,
            Kernel::Lsi => Some(&shared.lsi),
            Kernel::Lse => shared.lse.as_ref(),
        }
    }

    /// The last edge at or before the cycle being processed. An oscillator
    /// that starts up has had none.
    fn now(self, cx: &BusCx) -> Option<u64> {
        match self {
            Kernel::Pclk { from, divider } => Some((cx.cycle - from) / divider),
            _ => self.oscillator(cx)?.edge_at_or_before(cx.clock.time_of_edge(cx.cycle)),
        }
    }

    /// The `n`th edge after the cycle being processed.
    fn after(self, n: u64, cx: &BusCx) -> u64 {
        self.now(cx).map_or(n - 1, |now| now + n)
    }

    /// The HCLK cycle at which the chip sees an edge.
    fn cycle_of(self, edge: u64, cx: &BusCx) -> u64 {
        if let Kernel::Pclk { from, divider } = self {
            return from + edge * divider;
        }
        let time = self.oscillator(cx).and_then(|oscillator| oscillator.edge(edge));
        cx.clock.edge_at_or_after(time.expect("RCC keeps the kernel clock running"))
    }
}

/// The LPTIM's kernel, while ENABLE is set.
#[derive(Clone, Copy)]
struct Enabled {
    kernel: Kernel,
    /// The kernel edge from which the LPTIM is enabled.
    from: u64,
}

/// The counter.
#[derive(Clone, Copy)]
enum Counter {
    Stopped(u16),
    /// The kernel edge at which it was 0.
    Running(u64),
}

/// What happens next. Of those at one edge, the first happens first.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Event {
    ArrArrives,
    Start,
    Match,
}

/// The registers and the counter. Edges are the kernel clock's.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    arrm: bool,
    arrmie: bool,
    /// ARRM was set before ARRMIE, and requests nothing until it rises again.
    muted: bool,
    /// The HCLK cycle at which ARRM last rose.
    raised_at: u64,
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
    counter: Counter,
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
            Counter::Stopped(_) => None,
        };
        let events = [
            self.pending.map(|at| (at, Event::ArrArrives)),
            self.start.map(|at| (at, Event::Start)),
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
                    if matches!(self.counter, Counter::Stopped(_)) {
                        self.arr = self.written;
                    } else if self.cfgr & PRELOAD != 0 {
                        self.preload = Some(self.written);
                    } else if self.written <= self.count_at(Some(at)) {
                        return refused("an LPTIM_ARR that LPTIM_CNT has passed, without PRELOAD");
                    } else {
                        self.arr = self.written;
                    }
                }
                Event::Start => {
                    self.start = None;
                    if matches!(self.counter, Counter::Stopped(_)) {
                        self.counter = Counter::Running(at);
                    }
                }
                Event::Match => {
                    self.counter = Counter::Stopped(self.arr);
                    self.arr = self.preload.take().unwrap_or(self.arr);
                    (self.arrm, self.muted) = (true, false);
                    self.raised_at = kernel.cycle_of(at, cx);
                }
            }
        }
        Ok(())
    }

    /// When to wake next: at the next event, and at the cycle after ARRM
    /// rose, when it requests the interrupt.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let event = self.next_event().zip(self.enabled);
        let event = event.map(|((edge, _), enabled)| enabled.kernel.cycle_of(edge, cx));
        let request = Some(self.raised_at + 1).filter(|&cycle| self.arrm && cycle > cx.cycle);
        event.into_iter().chain(request).min()
    }

    /// Refuse Stop mode if it stops the counter, or if the interrupt could not
    /// wake the chip.
    fn stop(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.sync(cx)?;
        if self.arrm && self.arrmie {
            return refused("Stop mode with ARRM and ARRMIE set, which keeps the chip out of it");
        }
        let Some((enabled, _)) = self.enabled.zip(self.next_event()) else { return Ok(()) };
        if matches!(enabled.kernel, Kernel::Pclk { .. }) {
            return refused("Stop mode while the LPTIM counts PCLK, which it stops");
        }
        if self.arrmie && cx.shared::<Shared>().exti_lines & EXTI_LINE == 0 {
            return refused(
                "Stop mode with the LPTIM's interrupt on and its line 29 masked in EXTI_IMR, so \
                 that it does not wake the chip",
            );
        }
        Ok(())
    }

    // ---- registers ----

    /// The kernel clock that RCC_CCIPR selects, from the cycle being
    /// processed. Section 8.6.17: "10: No clock".
    fn kernel(cx: &BusCx) -> Result<Kernel, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let kernel = match shared.ccipr & LPTIMSEL {
            0 => Kernel::Pclk { from: cx.cycle, divider: shared.clocks.apb_divider() },
            LPTIM_LSI => Kernel::Lsi,
            LPTIM_LSE => Kernel::Lse,
            _ => return refused("enabling the LPTIM with no clock (RCC_CCIPR LPTIMSEL = 10)"),
        };
        if !matches!(kernel, Kernel::Pclk { .. })
            && kernel.oscillator(cx).and_then(Oscillator::started).is_none()
        {
            return refused("enabling the LPTIM while the oscillator that clocks it is off");
        }
        Ok(kernel)
    }

    /// Tell RCC that the LPTIM runs or stops, from `kernel`.
    fn hold(&self, kernel: Kernel, running: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold(self.gate, running);
        if matches!(kernel, Kernel::Pclk { .. }) {
            shared.clocks.hold_pclk(running);
        }
    }

    fn write_cr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(ENABLE | SNGSTRT | RSTARE) != 0 {
            return refused("a reserved bit of LPTIM_CR");
        }
        match (self.enabled, value & ENABLE != 0) {
            // Section 21.6.5: SNGSTRT "can only be set when LPTIM is enabled".
            (None, _) if value & SNGSTRT != 0 => {
                return refused("setting LPTIM_CR's SNGSTRT while ENABLE is clear");
            }
            (None, false) => {}
            (None, true) => {
                let kernel = Regs::kernel(cx)?;
                let from = kernel.after(2 * self.prescaler(), cx);
                self.enabled = Some(Enabled { kernel, from });
                self.hold(kernel, true, cx);
            }
            (Some(Enabled { kernel, .. }), false) => {
                if self.pending.is_some() {
                    return refused("clearing ENABLE before a write of LPTIM_ARR has arrived");
                }
                self.arr = self.preload.take().unwrap_or(self.arr);
                (self.enabled, self.start) = (None, None);
                self.counter = Counter::Stopped(0);
                self.hold(kernel, false, cx);
            }
            (Some(enabled), true) => {
                let stopped = matches!(self.counter, Counter::Stopped(_));
                if value & SNGSTRT != 0 && stopped && self.start.is_none() {
                    self.start = Some(self.arrival(enabled, cx));
                }
            }
        }
        self.rstare = value & RSTARE != 0;
        Ok(())
    }

    fn write_arr(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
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
    fn read_cnt(&mut self, cx: &BusCx) -> u32 {
        let now = self.enabled.and_then(|enabled| enabled.kernel.now(cx));
        let count = self.count_at(now);
        if self.rstare {
            self.counter = match (self.counter, now) {
                (Counter::Running(_), Some(now)) => Counter::Running(now),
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
            reg::ISR => bit(self.arrm, ARRM),
            // Write-only.
            reg::ICR => 0,
            reg::IER => bit(self.arrmie, ARRM),
            reg::CFGR => self.cfgr,
            reg::CR => {
                bit(self.enabled.is_some(), ENABLE)
                    | bit(self.start.is_some(), SNGSTRT)
                    | bit(self.rstare, RSTARE)
            }
            reg::ARR => u32::from(self.written),
            reg::CNT => self.read_cnt(cx),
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
            reg::ICR if value & !ARRM != 0 => return refused("a reserved bit of LPTIM_ICR"),
            reg::ICR => self.arrm &= value & ARRM == 0,
            reg::IER if value & !ARRM != 0 => return refused("a reserved bit of LPTIM_IER"),
            reg::IER => {
                let on = value & ARRM != 0;
                // Section 21.3.7.
                if self.enabled.is_some() && on != self.arrmie {
                    return refused("changing LPTIM_IER while ENABLE is set");
                }
                self.muted = on && (self.muted || !self.arrmie && self.arrm);
                self.arrmie = on;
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
            reg::CR => self.write_cr(value, cx)?,
            reg::ARR => self.write_arr(value, cx)?,
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.arrm && self.arrmie && !self.muted && self.raised_at < cycle;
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
            self.hold(enabled.kernel, false, cx);
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
