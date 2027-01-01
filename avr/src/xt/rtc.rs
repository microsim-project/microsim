//! The real-time counter and the periodic interrupt timer. DS40002204A chapter
//! 23.
//!
//! Both count CLK_RTC, the 32.768 kHz of OSCULP32K or that divided by 32, with
//! one prescaler. The counter counts each time the prescaler has counted as
//! many as PRESCALER says. "It will generate a compare interrupt and/or event
//! at the first count after the counter equals the Compare register value, and
//! an overflow interrupt and/or event at the first count after the counter
//! value equals the Period register value. The overflow will reset the counter
//! value to zero" (section 23.2). The PIT raises its flag as the prescaler's
//! bit for PERIOD goes to 1 (figure 23-2).
//!
//! A write of CTRLA, CNT, PER, CMP or PITCTRLA takes effect at the second edge
//! of CLK_RTC after it, and the register's busy flag is set until then. A
//! second write meanwhile faults, as the datasheet has the program check the
//! flag first. PER, CMP and the control registers read back at once, CNT once
//! the write has its effect.
//!
//! In power-down mode the PIT goes on, and in standby mode the counter too if
//! RUNSTDBY is set (section 23.8). A stopped counter holds.
//!
//! # Errata
//!
//! With [`Erratum::RtcPrescaler`] a write of CTRLA resets the prescaler. The
//! counter counts a period of it after that, or half a one with
//! [`Erratum::RtcHalfPeriod`]. With
//! [`Erratum::RtcStopsPit`] clearing RTCEN stops the PIT, and clearing PITEN
//! the counter. What starts the stopped one again is not said. A write that
//! enables it does in the model, and one that enables the other faults.
//!
//! # The tinyAVR 2-series
//!
//! Its prescaler can correct the frequency by CALIB parts in a million:
//! DS40002234B section 23.6. Which of a million cycles it adds or leaves out is
//! not documented, so that CORREN faults with a CALIB other than 0.
//!
//! # Not modelled
//!
//! The crystal and the EXTCLK and TOSC1 pins as sources of CLK_RTC, which
//! fault.
//!
//! # Not settled
//!
//! - What the prescaler holds as the first of the two is enabled. The datasheet
//!   has the first PIT interrupt come "anytime between enabling and a full
//!   period". The model starts it from zero.
//! - Whether the registers are busy as the chip starts, as "the RTC peripheral
//!   is used internally during device start-up". The model's are not.
//! - How long the synchronisation takes. Microchip's simulator has the busy
//!   flag set for five edges. It also sets the compare flag as the counter gets
//!   to CMP, not at the count after.
//! - What a change of CLKSEL does while either runs. It faults.
// TODO: measure these on an ATtiny1614.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;

use super::description::{Description, ModelledRegister, Series};
use super::errata::{Errata, Erratum};
use super::events::Generators;
use super::slpctrl::Mode;
use super::temp::Temp;
use super::ulp::Ulp;

const CTRLA: u32 = 0x00;
const STATUS: u32 = 0x01;
const INTCTRL: u32 = 0x02;
const INTFLAGS: u32 = 0x03;
const TEMP: u32 = 0x04;
const DBGCTRL: u32 = 0x05;
const CALIB: u32 = 0x06;
const CLKSEL: u32 = 0x07;
const CNT: u32 = 0x08;
const PER: u32 = 0x0A;
const CMP: u32 = 0x0C;
const PITCTRLA: u32 = 0x10;
const PITSTATUS: u32 = 0x11;
const PITINTCTRL: u32 = 0x12;
const PITINTFLAGS: u32 = 0x13;
const PITDBGCTRL: u32 = 0x15;

/// What the model starts from. PER is 0xFFFF, of two bytes. The 2-series alone
/// has CALIB.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: CTRLA, reset: Some(0) },
    ModelledRegister { name: "STATUS", offset: STATUS, reset: Some(0) },
    ModelledRegister { name: "INTCTRL", offset: INTCTRL, reset: Some(0) },
    ModelledRegister { name: "INTFLAGS", offset: INTFLAGS, reset: Some(0) },
    ModelledRegister { name: "TEMP", offset: TEMP, reset: Some(0) },
    ModelledRegister { name: "DBGCTRL", offset: DBGCTRL, reset: Some(0) },
    ModelledRegister { name: "CALIB", offset: CALIB, reset: Some(0) },
    ModelledRegister { name: "CLKSEL", offset: CLKSEL, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: CNT, reset: Some(0) },
    ModelledRegister { name: "PER", offset: PER, reset: None },
    ModelledRegister { name: "CMP", offset: CMP, reset: Some(0) },
    ModelledRegister { name: "PITCTRLA", offset: PITCTRLA, reset: Some(0) },
    ModelledRegister { name: "PITSTATUS", offset: PITSTATUS, reset: Some(0) },
    ModelledRegister { name: "PITINTCTRL", offset: PITINTCTRL, reset: Some(0) },
    ModelledRegister { name: "PITINTFLAGS", offset: PITINTFLAGS, reset: Some(0) },
    ModelledRegister { name: "PITDBGCTRL", offset: PITDBGCTRL, reset: Some(0) },
];

/// The bits of CTRLA. Section 23.12.1.
const RUNSTDBY: u8 = 1 << 7;
const PRESCALER_SHIFT: u8 = 3;
const PRESCALER: u8 = 0b1111 << PRESCALER_SHIFT;
const RTCEN: u8 = 1 << 0;
/// On the 2-series. DS40002234B section 23.13.1.
const CORREN: u8 = 1 << 2;
/// ERROR of CALIB. DS40002234B section 23.13.7.
const ERROR: u8 = 0x7F;
/// The bits of PITCTRLA. Section 23.12.11.
const PERIOD_SHIFT: u8 = 3;
const PERIOD: u8 = 0b1111 << PERIOD_SHIFT;
const PITEN: u8 = 1 << 0;
/// The bits of INTCTRL and INTFLAGS. Sections 23.12.3 and 23.12.4.
const COMPARE: usize = 1;
const OVERFLOW: usize = 0;
const RESERVED_PERIOD: u8 = 0xF;

/// The events OVF and CMP, and PIT_DIV8192 to PIT_DIV64, by their places among
/// the RTC's. Table 23-1.
const PIT_EVENTS_SHIFT: usize = 2;
const PIT_EVENTS: [u64; 8] = [8192, 4096, 2048, 1024, 512, 256, 128, 64];

/// The events that it generates, in the order of [`new`].
pub const EVENTS: [&str; 10] = [
    "RTC_OVF",
    "RTC_CMP",
    "PIT_DIV8192",
    "PIT_DIV4096",
    "PIT_DIV2048",
    "PIT_DIV1024",
    "PIT_DIV512",
    "PIT_DIV256",
    "PIT_DIV128",
    "PIT_DIV64",
];

/// The edges of CLK_RTC after which a write has its effect. Section 23.12.1:
/// "there is a latency of two RTC clock cycles".
const SYNC_EDGES: u64 = 2;

/// What OSCULP32K is divided by for INT1K. Section 23.12.7.
const INT1K_DIVIDER: u64 = 32;

/// How many times CLK_RTC the peripherals' clock has to be. Section 23.3.
const FASTER: u64 = 4;

/// A register that is synchronised, by its bit in STATUS but for PITCTRLA.
/// Section 23.12.2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Synced {
    Ctrla,
    Cnt,
    Per,
    Cmp,
    Pitctrla,
}

const SYNCED: [Synced; 5] =
    [Synced::Ctrla, Synced::Cnt, Synced::Per, Synced::Cmp, Synced::Pitctrla];

/// Whether the counter or the PIT runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Off,
    On,
    /// It is enabled, but clearing the other's enable bit has stopped it.
    Stopped,
}

/// The registers and the counts, as they are at an edge of CLK_RTC.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    errata: Errata,
    irqs: [u32; 2],
    clk_rtc: Ulp,
    hz: u64,
    /// Whether the chip has XOSC32K.
    has_crystal: bool,
    series: Series,
    calib: u8,
    clksel: u8,
    temp: Temp,
    /// CTRLA, CNT, PER, CMP and PITCTRLA as last written, by [`Synced`].
    written: [u16; 5],
    /// The same as they have their effect.
    active: [u16; 5],
    /// The edges at which they do.
    syncing: [Option<u64>; 5],
    intctrl: u8,
    /// The cycles at which OVF and CMP were set, if they are.
    flags: [Option<u64>; 2],
    pi_enabled: bool,
    /// The cycle at which the PIT's flag was set, if it is.
    pi: Option<u64>,
    dbgctrl: u8,
    pitdbgctrl: u8,
    /// The edge that the counts are of.
    edge: u64,
    prescaler: u64,
    counter: State,
    pit: State,
    /// The sleep mode that the chip is in, but for idle.
    asleep: Option<u32>,
    generators: Generators,
    /// The edges at which the events OVF and CMP last went high. They do for a
    /// period of CLK_RTC.
    pulses: [Option<u64>; 2],
}

pub type Rtc = Async<Regs>;

/// The RTC at `base` of a chip whose OSCULP32K runs at `hz`, requesting the
/// interrupts CNT and PIT of `irqs`, and generating the events of `generators`:
/// OVF, CMP, and PIT_DIV8192 to PIT_DIV64.
pub fn new(
    base: u16,
    irqs: [u32; 2],
    hz: u64,
    generators: Generators,
    device: &Description,
    errata: Errata,
) -> Rtc {
    let start = [0, 0, 0xFFFF, 0, 0];
    let regs = Regs {
        base: base.into(),
        errata,
        irqs,
        clk_rtc: Ulp::new(hz, 1),
        hz,
        has_crystal: device.has_crystal(),
        series: device.series,
        calib: 0,
        clksel: 0,
        temp: Temp::default(),
        written: start,
        active: start,
        syncing: [None; 5],
        intctrl: 0,
        flags: [None; 2],
        pi_enabled: false,
        pi: None,
        dbgctrl: 0,
        pitdbgctrl: 0,
        edge: 0,
        prescaler: 0,
        counter: State::Off,
        pit: State::Off,
        asleep: None,
        generators,
        pulses: [None; 2],
    };
    Async::new(regs, |cx: Cx<Regs>| async move {
        loop {
            let wake = cx.access(|regs, bus| {
                regs.catch_up(bus);
                let events = regs.events(bus);
                regs.generators.drive(events, bus);
                regs.next_edge().map(|edge| regs.clk_rtc.cycle_of(edge, bus))
            });
            let waits = [cx.written(), cx.clock_changed()].into_iter();
            first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
        }
    })
}

impl Regs {
    fn active(&self, register: Synced) -> u16 {
        self.active[register as usize]
    }

    fn counter_runs(&self) -> bool {
        let is_kept = match self.asleep {
            None => true,
            Some(mode) => {
                mode == Mode::Standby.code() && self.active(Synced::Ctrla) as u8 & RUNSTDBY != 0
            }
        };
        self.counter == State::On && is_kept
    }

    /// What the prescaler counts for each count of the counter.
    fn division(&self) -> u64 {
        1 << ((self.active(Synced::Ctrla) as u8 & PRESCALER) >> PRESCALER_SHIFT)
    }

    /// What the prescaler is ahead by for the counter: that counts as it gets
    /// to a multiple of the division.
    fn ahead(&self) -> u64 {
        if self.errata.has(Erratum::RtcHalfPeriod) { self.division() / 2 } else { 0 }
    }

    /// The PIT's period in edges, unless it is off.
    fn period(&self) -> Option<u64> {
        let period = (self.active(Synced::Pitctrla) as u8 & PERIOD) >> PERIOD_SHIFT;
        (self.pit == State::On && period != 0).then(|| 2 << period)
    }

    /// The counts of the counter to the next at which it raises a flag or
    /// wraps.
    fn counts(&self) -> u64 {
        let count = self.active(Synced::Cnt);
        let after = |register| self.active(register).checked_sub(count).map(|to| u64::from(to) + 1);
        let wrap = 0x1_0000 - u64::from(count);
        [after(Synced::Per), after(Synced::Cmp)].into_iter().flatten().fold(wrap, u64::min)
    }

    /// The next edge at which something happens.
    fn next_edge(&self) -> Option<u64> {
        let counted = self.counter_runs().then(|| {
            let division = self.division();
            self.edge + self.counts() * division - (self.prescaler + self.ahead()) % division
        });
        let interrupt = self.period().map(|period| {
            // The bit goes to 1 half a period after each multiple of it.
            let since = (self.prescaler + period / 2) % period;
            self.edge + period - since
        });
        let pulse = self.pulses.contains(&Some(self.edge)) && self.generators.used() != 0;
        let pulse = pulse.then_some(self.edge + 1);
        self.syncing
            .into_iter()
            .chain([counted, interrupt, pulse, self.next_level()])
            .flatten()
            .min()
    }

    /// Which of the PIT's events a channel has, by what each divides by.
    fn used_levels(&self) -> impl Iterator<Item = (usize, u64)> {
        let used = self.generators.used();
        let levels = PIT_EVENTS.into_iter().enumerate();
        let levels = levels.map(|(at, divider)| (PIT_EVENTS_SHIFT + at, divider));
        levels.filter(move |(at, _)| used >> at & 1 != 0)
    }

    /// The next edge at which one of the PIT's events changes, of those that a
    /// channel has.
    fn next_level(&self) -> Option<u64> {
        let halves = self.used_levels().map(|(_, divider)| divider / 2);
        let next = halves.map(|half| self.edge + half - self.prescaler % half).min();
        next.filter(|_| self.pit == State::On)
    }

    /// Which events are high, one bit each. Table 23-1.
    fn events(&self, cx: &mut BusCx) -> u32 {
        let pulses = self.pulses.iter().enumerate();
        let pulses = pulses.filter(|&(_, &edge)| edge == Some(self.edge));
        let mut high = pulses.fold(0, |high, (at, _)| high | 1 << at);
        if self.pit == State::On {
            // Each is a bit of the prescaler.
            let levels = self.used_levels();
            let levels = levels.filter(|(_, divider)| self.prescaler % divider >= divider / 2);
            high |= levels.fold(0, |high, (at, _)| high | 1 << at);
        } else if self.counter == State::On && self.used_levels().next().is_some() {
            cx.fault(PeripheralFault::Unmodelled {
                what: "an event of the PIT while the RTC runs and the PIT does not",
            });
        }
        high
    }

    /// Count up to the cycle being processed.
    fn catch_up(&mut self, cx: &BusCx) {
        let now = self.clk_rtc.edge(cx);
        while self.edge < now {
            let next = self.next_edge().map_or(now, |next| next.min(now));
            self.count_to(next, cx.cycle);
        }
    }

    /// Count to the edge `edge`, at which something happens for the first time,
    /// if anything does, and do that. It is the last by the cycle `cycle`.
    fn count_to(&mut self, edge: u64, cycle: u64) {
        let edges = edge - self.edge;
        self.edge = edge;
        let before = self.prescaler;
        if self.counter_runs() || self.pit == State::On {
            self.prescaler += edges;
        }
        if let Some(period) = self.period()
            && (before + period / 2) / period != (self.prescaler + period / 2) / period
        {
            self.pi.get_or_insert(cycle);
        }
        if self.counter_runs() {
            let periods = |prescaler| (prescaler + self.ahead()) / self.division();
            let counts = periods(self.prescaler) - periods(before);
            let count = u64::from(self.active(Synced::Cnt));
            if counts > 0 {
                let last = (count + counts - 1) as u16;
                let is = |register| self.active(register) == last;
                let (overflows, matches) = (is(Synced::Per), is(Synced::Cmp));
                if matches {
                    self.pulses[COMPARE] = Some(edge);
                    self.flags[COMPARE].get_or_insert(cycle);
                }
                if overflows {
                    self.pulses[OVERFLOW] = Some(edge);
                    self.flags[OVERFLOW].get_or_insert(cycle);
                }
                let next = if overflows { 0 } else { last.wrapping_add(1) };
                self.active[Synced::Cnt as usize] = next;
            }
        }
        for register in SYNCED {
            if self.syncing[register as usize] == Some(edge) {
                self.syncing[register as usize] = None;
                self.active[register as usize] = self.written[register as usize];
                self.synchronised(register);
            }
        }
    }

    /// A write of `register` has its effect.
    fn synchronised(&mut self, register: Synced) {
        let switched = |bit: u8, value: u16| value as u8 & bit != 0;
        // "The prescaler is OFF when both functions are OFF": section 23.5.2.2.
        let is_off = self.pit == State::Off && self.counter == State::Off;
        match register {
            Synced::Ctrla => {
                if is_off || self.errata.has(Erratum::RtcPrescaler) {
                    self.prescaler = 0;
                }
                if switched(RTCEN, self.active(register)) {
                    self.counter = State::On;
                } else {
                    self.counter = State::Off;
                    self.pit = self.stopped(self.pit);
                }
            }
            Synced::Pitctrla => {
                if switched(PITEN, self.active(register)) {
                    if is_off {
                        self.prescaler = 0;
                    }
                    self.pit = State::On;
                } else {
                    self.pit = State::Off;
                    self.counter = self.stopped(self.counter);
                }
            }
            Synced::Cnt | Synced::Per | Synced::Cmp => {}
        }
    }

    /// Have `register` take `value`.
    fn sync(&mut self, register: Synced, value: u16) -> Result<(), PeripheralFault> {
        if self.syncing[register as usize].is_some() {
            return Err(PeripheralFault::Undefined {
                what: "a write of a register of the RTC while its busy flag is set (RTC.STATUS or \
                       RTC.PITSTATUS)",
            });
        }
        self.written[register as usize] = value;
        self.syncing[register as usize] = Some(self.edge + SYNC_EDGES);
        Ok(())
    }

    /// The 16-bit register whose bytes are from the offset `offset`.
    fn wide(offset: u32) -> Option<Synced> {
        match offset & !1 {
            CNT => Some(Synced::Cnt),
            PER => Some(Synced::Per),
            CMP => Some(Synced::Cmp),
            _ => None,
        }
    }

    /// The source of CLK_RTC that `value` selects.
    fn select(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        let value = value & 0b11;
        if value == self.clksel {
            return Ok(());
        }
        let is_idle = self.counter == State::Off && self.pit == State::Off;
        if !is_idle || self.syncing.iter().any(Option::is_some) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of the RTC's clock while it runs or synchronises (RTC.CLKSEL)",
            });
        }
        let divider = match value {
            0 => 1,
            1 => INT1K_DIVIDER,
            2 if !self.has_crystal => {
                return Err(PeripheralFault::Undefined {
                    what: "a reserved source of the RTC's clock (RTC.CLKSEL)",
                });
            }
            _ => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the RTC's clock from a crystal or a pin (RTC.CLKSEL)",
                });
            }
        };
        self.clksel = value;
        self.clk_rtc = self.clk_rtc.divided(divider);
        self.edge = self.clk_rtc.edge(cx);
        Ok(())
    }

    /// CNT, which the program can read if its clock is fast enough.
    fn count(&self, cx: &BusCx) -> Result<u16, PeripheralFault> {
        let hz = if self.clksel == 0 { self.hz } else { self.hz / INT1K_DIVIDER };
        if self.counter == State::On && cx.clock.hz() < FASTER * hz {
            return Err(PeripheralFault::Undefined {
                what: "a read of RTC.CNT with CLK_PER less than four times as fast as CLK_RTC",
            });
        }
        Ok(self.active(Synced::Cnt))
    }

    /// What disabling the other of the two leaves one that was `state`.
    fn stopped(&self, state: State) -> State {
        if state == State::Off || !self.errata.has(Erratum::RtcStopsPit) {
            state
        } else {
            State::Stopped
        }
    }

    /// Refuse a correction of the frequency by CALIB, once CTRLA is `ctrla`.
    fn correct(&self, ctrla: u8) -> Result<(), PeripheralFault> {
        if ctrla & CORREN != 0 && self.calib & ERROR != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the correction of the crystal's error (RTC.CTRLA.CORREN)",
            });
        }
        Ok(())
    }

    /// Refuse to enable one of the two while the erratum has the other,
    /// `other`, stopped.
    fn enable(other: State) -> Result<(), PeripheralFault> {
        if other == State::Stopped {
            return Err(PeripheralFault::Unmodelled {
                what: "enabling the RTC or the PIT after disabling it has stopped the other one \
                       by an erratum (RTC.CTRLA or PITCTRLA)",
            });
        }
        Ok(())
    }
}

/// The byte of flags that `flags` are.
fn flag_bits(flags: [Option<u64>; 2]) -> u8 {
    u8::from(flags[0].is_some()) | u8::from(flags[1].is_some()) << 1
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        if let Some(register) = Regs::wide(offset) {
            let is_high = offset & 1 != 0;
            let value = match register {
                Synced::Cnt if !is_high => self.count(cx)?,
                _ => self.written[register as usize],
            };
            return Ok(self.temp.read(value, is_high).into());
        }
        let busy = |register: Synced| self.syncing[register as usize].is_some();
        let value = match offset {
            CTRLA => self.written[Synced::Ctrla as usize] as u8,
            STATUS => (0..4).map(|bit| u8::from(busy(SYNCED[bit])) << bit).sum(),
            INTCTRL => self.intctrl,
            INTFLAGS => flag_bits(self.flags),
            TEMP => self.temp.0,
            DBGCTRL => self.dbgctrl,
            CALIB if self.series == Series::Two => self.calib,
            CLKSEL => self.clksel,
            PITCTRLA => self.written[Synced::Pitctrla as usize] as u8,
            PITSTATUS => busy(Synced::Pitctrla).into(),
            PITINTCTRL => self.pi_enabled.into(),
            PITINTFLAGS => self.pi.is_some().into(),
            PITDBGCTRL => self.pitdbgctrl,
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
        self.catch_up(cx);
        let (offset, value) = (addr - self.base, value as u8);
        if let Some(register) = Regs::wide(offset) {
            return match self.temp.write(value, offset & 1 != 0) {
                Some(value) => self.sync(register, value),
                None => Ok(()),
            };
        }
        match offset {
            CTRLA => {
                if value & RTCEN != 0 {
                    Regs::enable(self.pit)?;
                }
                let later = if self.series == Series::Two { CORREN } else { 0 };
                let value = value & (RUNSTDBY | PRESCALER | RTCEN | later);
                self.correct(value)?;
                self.sync(Synced::Ctrla, value.into())?;
            }
            // Read-only.
            STATUS | PITSTATUS => {}
            INTCTRL => self.intctrl = value & 0b11,
            INTFLAGS => {
                for (bit, flag) in self.flags.iter_mut().enumerate() {
                    flag.take_if(|_| value >> bit & 1 != 0);
                }
            }
            TEMP => self.temp.0 = value,
            // What halts the RTC while a debugger halts the CPU, which the
            // simulation does not do to a chip.
            DBGCTRL => self.dbgctrl = value & 1,
            PITDBGCTRL => self.pitdbgctrl = value & 1,
            CALIB if self.series == Series::Two => {
                self.calib = value;
                self.correct(self.written[Synced::Ctrla as usize] as u8)?;
            }
            CLKSEL => self.select(value, cx)?,
            PITCTRLA => {
                if (value & PERIOD) >> PERIOD_SHIFT == RESERVED_PERIOD {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved period of the PIT (RTC.PITCTRLA.PERIOD)",
                    });
                }
                if value & PITEN != 0 {
                    Regs::enable(self.counter)?;
                }
                self.sync(Synced::Pitctrla, (value & (PERIOD | PITEN)).into())?;
            }
            PITINTCTRL => self.pi_enabled = value & 1 != 0,
            PITINTFLAGS => {
                self.pi.take_if(|_| value & 1 != 0);
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let is_set = |flag: &Option<u64>| flag.is_some_and(|set| cycle > set);
        let counter = (0..2).any(|bit| self.intctrl >> bit & 1 != 0 && is_set(&self.flags[bit]));
        let pit = self.pi_enabled && is_set(&self.pi);
        u64::from(counter) << self.irqs[0] | u64::from(pit) << self.irqs[1]
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        self.generators.use_only(signal);
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.catch_up(cx);
        self.asleep = mode;
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.generators.drive(0, cx);
        self.clone_from(initial);
        self.edge = self.clk_rtc.edge(cx);
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
