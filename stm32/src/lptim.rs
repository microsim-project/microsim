//! The low-power timers LPTIM1 and LPTIM2 of the STM32G0.
//!
//! RM0444 rev 6 chapter 26. A 16-bit counter with a prescaler, a compare and an
//! auto-reload register, an output, and an interrupt. LPTIM1 has the full set
//! of features, LPTIM2 the same without the encoder (table 135), whose bits
//! are reserved on it.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which count in [`Regs::sync`] before every access,
//! and the function wakes at each event to drive the output and to raise the
//! interrupt. The output is the signal `<name>_OUT`, which the GPIO ports route
//! to pins in alternate-function mode.
//!
//! # Timing model
//!
//! The kernel clock is PCLK (RCC_CCIPR LPTIMxSEL = 00): HCLK divided by the APB
//! prescaler, which cannot change while the LPTIM is enabled. The counter
//! clock is the kernel clock divided by PRESC (section 26.4.6). The LPTIM is
//! enabled two counter clocks after ENABLE is set (section 26.4.13).
//!
//! What the registers send to the kernel takes three kernel cycles to arrive:
//! a software start (section 26.4.7), COUNTRST (section 26.7.5), and a write
//! of LPTIM_ARR or LPTIM_CMP, which sets ARROK or CMPOK when it arrives
//! (section 26.4.11). None arrives before the LPTIM is enabled. COUNTRST reads
//! as 1 until it arrives, and SNGSTRT and CNTSTRT until the start does.
//!
//! The counter starts at 0 and steps once each counter clock. CMPM is set when
//! it reaches LPTIM_CMP and ARRM when it reaches LPTIM_ARR. A counter clock
//! later it goes back to 0, which ends the period: there LPTIM_ARR and
//! LPTIM_CMP take what was written to them with PRELOAD set, and in one-shot
//! mode the counter stops (section 26.4.8). Without PRELOAD, or while the
//! counter is stopped, a write takes effect when it arrives. SNGSTRT while the
//! counter runs makes it stop at the end of the period, and CNTSTRT while it
//! runs in one-shot mode keeps it going.
//!
//! The output reflects the comparison, inverted with WAVPOL (section 26.4.10):
//! it is set when the counter exceeds LPTIM_CMP and reset when it goes back to
//! 0, a count after it reaches LPTIM_ARR. Section 26.4.10 has the output reset
//! "as soon as a match occurs between the LPTIM_ARR and the LPTIM_CNT
//! registers", but a revision B STM32G071 keeps it set while CNT is ARR
//! (ENG-1147, 2026-12-22). In set-once mode (WAVE) it is not reset. While the
//! counter is stopped it holds the inactive level, WAVPOL, which shows as soon
//! as LPTIM_CFGR is written, before ENABLE.
//!
//! A flag requests the interrupt from the cycle after it rises while its enable
//! is set. An enable set while its flag is already set does not request it
//! until the flag rises again (section 26.6). The request is on EXTI's line 29
//! for LPTIM1 and 30 for LPTIM2 (table 65), and sends the core an event as it
//! rises if EXTI_EMR1 unmasks the line.
//!
//! RSTARE makes each read of LPTIM_CNT reset the counter (section 26.4.14).
//! Clearing ENABLE resets the kernel: the counter stops at 0 and the output
//! goes back to the inactive level.
//!
//! A revision B STM32G071 bears out the timing above where no document gives
//! it (ENG-1147, 2026-12-22): ARROK and CMPOK rise at the third kernel clock
//! edge after the write, the first count at the fourth after a software
//! start, and clearing ENABLE brings the output to its inactive level within
//! about 14 HCLK cycles, whatever the kernel clock, and the counter to 0.
//!
//! The registers take words (section 26.7), and a byte or half-word access is
//! the word that the APB bridge makes of it (see [`crate::apb`]).
//!
//! Not modelled, and a fault when selected: a kernel clock other than PCLK,
//! the external clock and the counting of Input1's edges (CKSEL, COUNTMODE),
//! the encoder (ENC), external triggers (TRIGEN) and the timeout function
//! (TIMOUT). The glitch filters, the trigger selector, the clock polarity and
//! the input multiplexers are kept, as they act only on those inputs.
//!
//! Stop mode stops PCLK, and the LPTIM holds its count and its output until
//! the chip runs again. "The functionality in Stop mode (including wake-up) is
//! supported only when the clock is LSI or LSE" (section 5.2). A flag that is
//! set with its interrupt enabled keeps the chip from entering it (tables 31
//! and 32), which the model refuses.
//!
//! RCC may stop the LPTIM's clock. While it counts, or something is on its way
//! to the kernel, the LPTIM stands still until the clock is back, which is a
//! finding, and then goes on where it was. With an APB prescaler above 1 that
//! is a fault, as PCLK need not have an edge where the LPTIM goes on.
//!
//! ES0418 rev 6 section 2.9 has two errata in which the interrupt sticks and
//! keeps the chip out of Stop mode, and neither is modelled: 2.9.1, clearing
//! ENABLE "within a small time window around one LPTIM interrupt occurrence",
//! and 2.9.2, clearing a flag whose interrupt is disabled as its event comes
//! again.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use crate::apb::Word;
use crate::exti::DirectLine;
use crate::gate::{Gate, Hold};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

/// The electrical characteristics of the model's driver on the output
/// signal, a net inside the chip that nothing outside loads.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const ISR: u32 = 0x00;
    pub const ICR: u32 = 0x04;
    pub const IER: u32 = 0x08;
    pub const CFGR: u32 = 0x0C;
    pub const CR: u32 = 0x10;
    pub const CMP: u32 = 0x14;
    pub const ARR: u32 = 0x18;
    pub const CNT: u32 = 0x1C;
    pub const CFGR2: u32 = 0x24;
}

// LPTIM_ISR, LPTIM_ICR and LPTIM_IER (sections 26.7.1 to 26.7.3).
pub const CMPM: u32 = 1 << 0;
pub const ARRM: u32 = 1 << 1;
pub const EXTTRIG: u32 = 1 << 2;
pub const CMPOK: u32 = 1 << 3;
pub const ARROK: u32 = 1 << 4;
/// UP and DOWN, of the encoder.
const DIRECTION: u32 = 0b11 << 5;

// LPTIM_CFGR (section 26.7.4).
const CKSEL: u32 = 1 << 0;
const CKPOL: u32 = 0b11 << 1;
const PRESC: u32 = 0b111 << 9;
const TRIGEN: u32 = 0b11 << 17;
const TIMOUT: u32 = 1 << 19;
pub const WAVE: u32 = 1 << 20;
pub const WAVPOL: u32 = 1 << 21;
pub const PRELOAD: u32 = 1 << 22;
const COUNTMODE: u32 = 1 << 23;
const ENC: u32 = 1 << 24;
/// CFGR's bits, on LPTIM2 without ENC: CKSEL, CKPOL, CKFLT, TRGFLT, PRESC,
/// TRIGSEL, TRIGEN, TIMOUT, WAVE, WAVPOL, PRELOAD and COUNTMODE.
const CFGR_BITS: u32 = 0x00FE_EEDF;

// LPTIM_CR (section 26.7.5).
pub const ENABLE: u32 = 1 << 0;
pub const SNGSTRT: u32 = 1 << 1;
pub const CNTSTRT: u32 = 1 << 2;
pub const COUNTRST: u32 = 1 << 3;
pub const RSTARE: u32 = 1 << 4;

// LPTIM_CFGR2 (section 26.7.9).
const IN1SEL: u32 = 0b11;
const IN2SEL: u32 = 0b11 << 4;

/// The registers of an LPTIM.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "CFGR", offset: reg::CFGR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "CMP", offset: reg::CMP, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(1) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
];

/// Add an LPTIM, with its output signal.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let name = &description.name;
    // LPTIM1 is the full one. Table 65 has its EXTI line, and LPTIM2's.
    let (encoder, line) = match description.variant.as_deref() {
        Some("full") => (true, 29),
        Some("reduced") => (false, 30),
        other => panic!("{name} is neither a full nor a reduced LPTIM: {other:?}"),
    };
    let signal = cx.signal(&format!("{name}_OUT"));
    let out = cx.sim.driver_add(signal, INTERNAL);
    let &[irq] = description.interrupts.as_slice() else { panic!("an LPTIM has one interrupt") };
    let regs = Regs::new(description, encoder, cx.gate(name), irq, line, out);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up and drive the output, again at each event and whenever a
/// register is written.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            regs.sync(bus.cycle);
            regs.output_drive(bus);
            regs.tell_gate(bus);
            regs.line.follow(regs.interrupts(bus.cycle) != 0, bus);
            regs.next_wake(bus.cycle)
        });
        first([cx.written()].into_iter().chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// A write on its way from the registers to the kernel.
#[derive(Clone, Copy)]
struct Pending {
    /// The HCLK cycle at which it arrives.
    at: u64,
    value: u16,
}

/// The counter, while it runs.
#[derive(Clone, Copy)]
struct Run {
    /// The HCLK cycle at which the counter was 0, at the start of the
    /// period.
    origin: u64,
    one_shot: bool,
    /// Whether the compare and the auto-reload match of this period have
    /// happened.
    compared: bool,
    matched: bool,
}

/// What happens next.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum Event {
    ArrArrives,
    CmpArrives,
    Reset,
    Start,
    Compare,
    Match,
    End,
}

/// The registers and the counter.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    /// LPTIM1's encoder, which LPTIM2 lacks.
    encoder: bool,
    gate: Gate,
    /// What the gate was last told: see [`Regs::tell_gate`].
    told: Hold,
    irq: u32,
    /// The line in EXTI that the interrupt request is on.
    line: DirectLine,
    out: DriverId,
    /// What the output driver last drove: None before the first time.
    driven: Option<bool>,
    isr: u32,
    ier: u32,
    /// Enabled flags that request nothing until they rise again.
    muted: u32,
    /// The HCLK cycle at which each flag last rose, by bit.
    raised_at: [u64; 5],
    cfgr: u32,
    cfgr2: u32,
    /// ENABLE and RSTARE.
    cr: u32,
    /// The HCLK cycle at which ENABLE was set, while it is.
    enabled_at: Option<u64>,
    /// HCLK cycles per kernel cycle, read from the clock tree when ENABLE is
    /// set. The clock tree keeps it while ENABLE is.
    kernel: u64,
    /// The values the counter compares with.
    arr: u16,
    cmp: u16,
    /// What was last written, for reading back.
    arr_written: u16,
    cmp_written: u16,
    arr_pending: Option<Pending>,
    cmp_pending: Option<Pending>,
    /// Values that have arrived with PRELOAD while the counter ran, for the
    /// end of the period.
    arr_preload: Option<u16>,
    cmp_preload: Option<u16>,
    /// A software start on its way: its cycle, and whether it is one-shot.
    start: Option<(u64, bool)>,
    /// COUNTRST on its way: the cycle at which it arrives.
    reset: Option<u64>,
    run: Option<Run>,
    /// The set-once output, once set.
    set_once: bool,
}

impl Regs {
    fn new(
        description: &PeripheralDescription,
        encoder: bool,
        gate: Gate,
        irq: u32,
        line: u32,
        out: DriverId,
    ) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            encoder,
            gate,
            told: Hold::Idle,
            irq,
            line: DirectLine::new(line),
            out,
            driven: None,
            isr: 0,
            ier: 0,
            muted: 0,
            raised_at: [0; 5],
            cfgr: 0,
            cfgr2: 0,
            cr: 0,
            enabled_at: None,
            kernel: 1,
            // Section 26.7.7: ARR resets to 1.
            arr: 1,
            cmp: 0,
            arr_written: 1,
            cmp_written: 0,
            arr_pending: None,
            cmp_pending: None,
            arr_preload: None,
            cmp_preload: None,
            start: None,
            reset: None,
            run: None,
            set_once: false,
        }
    }

    /// The prescaler's division factor (section 26.4.6).
    fn prescaler(&self) -> u64 {
        1 << ((self.cfgr & PRESC) >> 9)
    }

    /// HCLK cycles per counter clock.
    fn period(&self) -> u64 {
        self.kernel * self.prescaler()
    }

    /// The HCLK cycle from which the LPTIM is enabled, two counter clocks
    /// after ENABLE was set.
    fn enabled_from(&self) -> Option<u64> {
        self.enabled_at.map(|at| at + 2 * self.period())
    }

    /// The HCLK cycle at which something sent to the kernel at `cycle`
    /// arrives: three kernel cycles later, and not before the LPTIM is
    /// enabled.
    fn arrival(&self, cycle: u64) -> u64 {
        cycle.max(self.enabled_from().unwrap_or(cycle)) + 3 * self.kernel
    }

    /// The counter at `cycle`, at or after the last event.
    fn count_at(&self, cycle: u64) -> u16 {
        self.run.map_or(0, |run| ((cycle - run.origin) / self.period()) as u16)
    }

    fn raise(&mut self, flag: u32, cycle: u64) {
        self.isr |= flag;
        self.muted &= !flag;
        self.raised_at[flag.trailing_zeros() as usize] = cycle;
    }

    // ---- the counter ----

    /// The next event, and its HCLK cycle.
    fn next_event(&self) -> Option<(u64, Event)> {
        let mut events = Vec::new();
        events.extend(self.arr_pending.map(|pending| (pending.at, Event::ArrArrives)));
        events.extend(self.cmp_pending.map(|pending| (pending.at, Event::CmpArrives)));
        events.extend(self.reset.map(|at| (at, Event::Reset)));
        events.extend(self.start.map(|(at, _)| (at, Event::Start)));
        if let Some(run) = self.run {
            let tick = |count: u16| run.origin + u64::from(count) * self.period();
            if !run.compared && self.cmp <= self.arr {
                events.push((tick(self.cmp), Event::Compare));
            }
            if !run.matched {
                events.push((tick(self.arr), Event::Match));
            }
            events.push((tick(self.arr) + self.period(), Event::End));
        }
        events.into_iter().min()
    }

    /// Catch up with every event at or before `cycle`.
    pub fn sync(&mut self, cycle: u64) {
        while let Some((at, event)) = self.next_event()
            && at <= cycle
        {
            self.handle(at, event);
        }
    }

    fn handle(&mut self, at: u64, event: Event) {
        match event {
            Event::ArrArrives => {
                let value = self.arr_pending.take().map(|pending| pending.value);
                self.raise(ARROK, at);
                self.arrive(value, true, at);
            }
            Event::CmpArrives => {
                let value = self.cmp_pending.take().map(|pending| pending.value);
                self.raise(CMPOK, at);
                self.arrive(value, false, at);
            }
            Event::Reset => {
                self.reset = None;
                if let Some(run) = &mut self.run {
                    *run = Run { origin: at, compared: false, matched: false, ..*run };
                }
            }
            Event::Start => {
                let (_, one_shot) = self.start.take().expect("a start is due");
                self.run = Some(Run { origin: at, one_shot, compared: false, matched: false });
            }
            Event::Compare => {
                self.raise(CMPM, at);
                self.run.as_mut().expect("running").compared = true;
            }
            Event::Match => {
                self.raise(ARRM, at);
                self.run.as_mut().expect("running").matched = true;
            }
            Event::End => {
                let run = self.run.expect("running");
                self.arr = self.arr_preload.take().unwrap_or(self.arr);
                self.cmp = self.cmp_preload.take().unwrap_or(self.cmp);
                self.run = (!run.one_shot).then_some(Run {
                    origin: at,
                    compared: false,
                    matched: false,
                    ..run
                });
            }
        }
    }

    /// A write of LPTIM_ARR (`arr`) or LPTIM_CMP arriving at the kernel at
    /// `at`. With PRELOAD it waits for the end of the period while the
    /// counter runs. Otherwise it takes effect now, and a compare already
    /// passed in this period does not happen.
    fn arrive(&mut self, value: Option<u16>, arr: bool, at: u64) {
        let Some(value) = value else { return };
        if self.run.is_some() && self.cfgr & PRELOAD != 0 {
            *(if arr { &mut self.arr_preload } else { &mut self.cmp_preload }) = Some(value);
            return;
        }
        *(if arr { &mut self.arr } else { &mut self.cmp }) = value;
        let count = self.count_at(at);
        if let Some(run) = &mut self.run
            && !arr
            && value < count
        {
            run.compared = true;
        }
    }

    /// The comparison's result at `cycle`, before WAVPOL: whether the counter
    /// has exceeded LPTIM_CMP in this period, or in set-once mode whether it
    /// has exceeded LPTIM_CMP since it was enabled.
    fn compare_output(&mut self, cycle: u64) -> bool {
        let Some(_) = self.run else { return self.set_once };
        let count = self.count_at(cycle);
        let above = count > self.cmp;
        if self.cfgr & WAVE != 0 {
            self.set_once |= above;
            return self.set_once;
        }
        above
    }

    fn output_drive(&mut self, cx: &mut BusCx) {
        let level = self.compare_output(cx.cycle) != (self.cfgr & WAVPOL != 0);
        if self.driven != Some(level) {
            self.driven = Some(level);
            cx.drive(self.out, if level { Drive::High } else { Drive::Low });
        }
    }

    /// Tell the gate what closing it would do to the LPTIM now, if that
    /// changed.
    fn tell_gate(&mut self, cx: &mut BusCx) {
        let hold = if self.next_event().is_none() {
            Hold::Idle
        } else if self.kernel > 1 {
            Hold::Unstoppable("stopping the clock of a running LPTIM with an APB prescaler above 1")
        } else {
            Hold::Working("an LPTIM")
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    /// When to wake next: at the next event, at the next change of the
    /// output, and at the cycle after a flag rose, when it requests the
    /// interrupt.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let event = self.next_event().map(|(at, _)| at);
        let output = self.run.and_then(|run| {
            let tick = |count: u16| run.origin + u64::from(count) * self.period();
            let set = u32::from(self.cmp) + 1;
            // The reset is at the end of the period, an event.
            (set <= u32::from(self.arr)).then(|| tick(set as u16)).filter(|&at| at > cycle)
        });
        let flag = self.raised_at.iter().map(|at| at + 1).filter(|&at| at > cycle).min();
        [event, output, flag].into_iter().flatten().min()
    }

    // ---- registers ----

    fn access_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an LPTIM with its clock disabled in RCC",
            });
        }
        Ok(())
    }

    /// The bits of the interrupt registers: UP and DOWN only with the
    /// encoder.
    fn flag_bits(&self) -> u32 {
        CMPM | ARRM | EXTTRIG | CMPOK | ARROK | if self.encoder { DIRECTION } else { 0 }
    }

    /// Registers that may only change while ENABLE is clear (sections
    /// 26.4.13, 26.7.3, 26.7.4 and 26.7.9).
    fn while_disabled(
        &self,
        old: u32,
        new: u32,
        what: &'static str,
    ) -> Result<(), PeripheralFault> {
        if self.enabled_at.is_some() && old != new {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    fn cfgr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let bits = CFGR_BITS | if self.encoder { ENC } else { 0 };
        let refused = [
            (!bits, "a reserved bit of LPTIM_CFGR"),
            (CKSEL, "an LPTIM clocked through Input1 (LPTIM_CFGR CKSEL)"),
            (COUNTMODE, "an LPTIM counting the edges of Input1 (LPTIM_CFGR COUNTMODE)"),
            (ENC, "the LPTIM encoder mode (LPTIM_CFGR ENC)"),
            (TRIGEN, "an LPTIM started by an external trigger (LPTIM_CFGR TRIGEN)"),
            (TIMOUT, "the LPTIM timeout function (LPTIM_CFGR TIMOUT)"),
        ];
        if let Some(&(_, what)) = refused.iter().find(|&&(field, _)| value & field != 0) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        if value & CKPOL == CKPOL {
            return Err(PeripheralFault::Unmodelled {
                what: "LPTIM_CFGR CKPOL = 11, which RM0444 rev 6 section 26.7.4 does not allow",
            });
        }
        self.while_disabled(self.cfgr, value, "changing LPTIM_CFGR while ENABLE is set")?;
        self.cfgr = value;
        Ok(())
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(ENABLE | SNGSTRT | CNTSTRT | COUNTRST | RSTARE) != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of LPTIM_CR" });
        }
        let commands = value & !ENABLE;
        match (self.enabled_at.is_some(), value & ENABLE != 0) {
            // Section 26.4.7: "Any write on these bits when the timer is
            // disabled will be discarded by hardware." Section 26.7.5 says
            // the same of COUNTRST and RSTARE.
            (false, false) => Ok(()),
            (false, true) if commands != 0 => Err(PeripheralFault::Unmodelled {
                what: "setting LPTIM_CR's ENABLE together with another of its bits",
            }),
            (false, true) => {
                self.enable(true, cx);
                Ok(())
            }
            (true, false) => self.disable(cx),
            (true, true) => self.command(commands, cx.cycle),
        }
    }

    fn enable(&mut self, on: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.pclk_hold(on);
        self.kernel = shared.clocks.apb_divider();
        self.enabled_at = on.then_some(cx.cycle);
        self.cr = u32::from(on);
    }

    fn disable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.arr_pending.is_some() || self.cmp_pending.is_some() || self.reset.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing ENABLE before a write of LPTIM_ARR, LPTIM_CMP or COUNTRST arrives",
            });
        }
        self.enable(false, cx);
        (self.start, self.run, self.set_once) = (None, None, false);
        (self.arr_preload, self.cmp_preload) = (None, None);
        Ok(())
    }

    /// SNGSTRT, CNTSTRT, COUNTRST and RSTARE, written while enabled.
    fn command(&mut self, commands: u32, cycle: u64) -> Result<(), PeripheralFault> {
        if commands & COUNTRST != 0 && self.reset.is_some() {
            // Section 26.7.5: "COUNTRST must never be set to '1' by software
            // before it is already cleared to '0' by hardware."
            return Err(PeripheralFault::Unmodelled {
                what: "setting LPTIM_CR's COUNTRST before it has cleared",
            });
        }
        let start = commands & (SNGSTRT | CNTSTRT);
        if start == SNGSTRT | CNTSTRT {
            return Err(PeripheralFault::Unmodelled {
                what: "setting LPTIM_CR's SNGSTRT and CNTSTRT together",
            });
        }
        if start != 0 && self.run.is_none() {
            self.values_check(self.arr_written, self.cmp_written)?;
        }
        self.cr = ENABLE | commands & RSTARE;
        if commands & COUNTRST != 0 {
            self.reset = Some(self.arrival(cycle));
        }
        let one_shot = start == SNGSTRT;
        if start != 0 {
            if let Some(run) = &mut self.run {
                run.one_shot = one_shot;
            } else {
                let at = self.start.map_or_else(|| self.arrival(cycle), |(at, _)| at);
                self.start = Some((at, one_shot));
            }
        }
        Ok(())
    }

    /// Section 26.4.10: the waveforms "require that the LPTIM_ARR register
    /// value be strictly greater than the LPTIM_CMP register value".
    fn values_check(&self, arr: u16, cmp: u16) -> Result<(), PeripheralFault> {
        if arr <= cmp {
            return Err(PeripheralFault::Unmodelled {
                what: "an LPTIM counting with LPTIM_ARR not above LPTIM_CMP",
            });
        }
        Ok(())
    }

    fn compare_write(&mut self, value: u32, arr: bool, cycle: u64) -> Result<(), PeripheralFault> {
        if value > 0xFFFF {
            return Err(PeripheralFault::Unmodelled {
                what: if arr {
                    "a reserved bit of LPTIM_ARR"
                } else {
                    "a reserved bit of LPTIM_CMP"
                },
            });
        }
        if self.enabled_at.is_none() {
            // Sections 26.7.6 and 26.7.7: they "must only be modified when the
            // LPTIM is enabled".
            return Err(PeripheralFault::Unmodelled {
                what: if arr {
                    "writing LPTIM_ARR while ENABLE is clear"
                } else {
                    "writing LPTIM_CMP while ENABLE is clear"
                },
            });
        }
        let pending = if arr { self.arr_pending } else { self.cmp_pending };
        if pending.is_some() {
            // Section 26.4.11: "Any successive write before respectively the
            // ARROK flag or the CMPOK flag be set, will lead to unpredictable
            // results."
            return Err(PeripheralFault::Unmodelled {
                what: if arr {
                    "writing LPTIM_ARR before the last write to it has arrived (ARROK)"
                } else {
                    "writing LPTIM_CMP before the last write to it has arrived (CMPOK)"
                },
            });
        }
        let value = value as u16;
        let (new_arr, new_cmp) =
            if arr { (value, self.cmp_written) } else { (self.arr_written, value) };
        let at = self.arrival(cycle);
        if self.run.is_some() || self.start.is_some() {
            self.values_check(new_arr, new_cmp)?;
            if arr && self.cfgr & PRELOAD == 0 && self.run.is_some() && value < self.count_at(at) {
                return Err(PeripheralFault::Unmodelled {
                    what: "lowering LPTIM_ARR below LPTIM_CNT without PRELOAD",
                });
            }
        }
        let pending = Some(Pending { at, value });
        if arr {
            (self.arr_written, self.arr_pending) = (value, pending);
        } else {
            (self.cmp_written, self.cmp_pending) = (value, pending);
        }
        Ok(())
    }

    /// LPTIM_CNT, which a read resets with RSTARE.
    fn cnt_read(&mut self, cycle: u64) -> u32 {
        let count = self.count_at(cycle);
        if self.cr & RSTARE != 0
            && let Some(run) = &mut self.run
        {
            *run = Run { origin: cycle, compared: false, matched: false, ..*run };
        }
        u32::from(count)
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requested = (0..5).any(|bit| {
            let flag = 1 << bit;
            self.isr & self.ier & !self.muted & flag != 0 && self.raised_at[bit] < cycle
        });
        if requested { 1 << self.irq } else { 0 }
    }
}

impl Regs {
    fn register_read(&mut self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.access_check(cx)?;
        Ok(match addr - self.base {
            reg::ISR => self.isr,
            reg::ICR => 0,
            reg::IER => self.ier,
            reg::CFGR => self.cfgr,
            reg::CR => {
                let start =
                    self.start.map_or(0, |(_, one_shot)| if one_shot { SNGSTRT } else { CNTSTRT });
                let reset = if self.reset.is_some() { COUNTRST } else { 0 };
                self.cr | start | reset
            }
            reg::CMP => u32::from(self.cmp_written),
            reg::ARR => u32::from(self.arr_written),
            reg::CNT => self.cnt_read(cx.cycle),
            reg::CFGR2 => self.cfgr2,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn register_write(
        &mut self,
        addr: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.access_check(cx)?;
        match addr - self.base {
            // Read-only.
            reg::ISR | reg::CNT => {}
            reg::ICR => {
                if value & !self.flag_bits() != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of LPTIM_ICR",
                    });
                }
                self.isr &= !value;
            }
            reg::IER => {
                if value & !self.flag_bits() != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of LPTIM_IER",
                    });
                }
                self.while_disabled(self.ier, value, "changing LPTIM_IER while ENABLE is set")?;
                // Section 26.6: "If any bit in the LPTIM_IER register
                // (Interrupt Enable Register) is set after that its
                // corresponding flag in the LPTIM_ISR register (Status
                // Register) is set, the interrupt is not asserted."
                self.muted = (self.muted | value & !self.ier & self.isr) & value;
                self.ier = value;
            }
            reg::CFGR => self.cfgr_write(value)?,
            reg::CR => self.cr_write(value, cx)?,
            reg::CMP => self.compare_write(value, false, cx.cycle)?,
            reg::ARR => self.compare_write(value, true, cx.cycle)?,
            reg::CFGR2 => {
                let bits = IN1SEL | if self.encoder { IN2SEL } else { 0 };
                if value & !bits != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of LPTIM_CFGR2",
                    });
                }
                self.while_disabled(self.cfgr2, value, "changing LPTIM_CFGR2 while ENABLE is set")?;
                self.cfgr2 = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

/// Each access first catches the counter up. A byte or half-word access is the
/// word that the APB bridge makes of it.
impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.sync(cx.cycle);
        let word = Word::of(addr, size);
        self.register_read(word.addr, cx).map(|value| word.read(value))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.sync(cx.cycle);
        let word = Word::of(addr, size);
        let reserved = if word.addr - self.base == reg::ICR { !self.flag_bits() } else { 0 };
        self.register_write(word.addr, word.written_but(value, reserved), cx)?;
        self.output_drive(cx);
        self.tell_gate(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        if self.enabled_at.is_some() {
            shared.clocks.pclk_hold(false);
        }
        self.clone_from(initial);
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() {
            self.sync(cx.cycle);
            if self.isr & self.ier != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "Stop, Standby or Shutdown mode with a flag of LPTIM_ISR set whose \
                           interrupt is enabled, which aborts the entry",
                });
            }
        }
        Ok(false)
    }
}

#[doc(hidden)]
pub mod inputs;
#[cfg(all(test, feature = "stm32g0"))]
mod tests;
#[cfg(feature = "stm32u5")]
pub mod u5;
