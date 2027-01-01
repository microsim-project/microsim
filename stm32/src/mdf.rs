//! ADF1, the audio digital filter of the STM32U5: RM0456 rev 7 chapter 40.
//!
//! It makes samples of the stream of bits that a sigma-delta modulator such as
//! a digital microphone sends. The clock generator CKGEN divides the kernel
//! clock that ADF1SEL in RCC_CCIPR3 selects into the processing clock, and that
//! into the clock on CCK0 and CCK1. The serial interface SITF0 takes the bits
//! with that clock, with one from outside, or from a Manchester code: see
//! `serial`. The filter decimates them with a CIC filter of the fourth or
//! fifth order, and scales, reshapes and high-passes what that gives: see
//! `chain`. Its samples go to a FIFO of four. The sound activity detector SAD
//! compares them with a threshold or with the noise around: see `sad`.
//!
//! All the modes of acquisition have a model, and so have the discarded samples
//! (NBDIS), the skipped bits (SKPDLY), the trigger on EXTI line 15, TRGO, the
//! interrupt and the DMA requests. The ADF works in Stop 0 to Stop 2 with its
//! kernel clock on MSIK and ADF1AMEN in RCC_SRDAMR set.
//!
//! Where the manual leaves something open or contradicts itself, the model
//! has:
//!
//! - The reshape filter is fitted to its frequency response in figure 370, and
//!   the high-pass filter to its cut-off frequencies, as the manual has no
//!   coefficients. Their samples may differ from the chip's in the last bits.
//! - A gain below 0 dB rounds down.
//! - Each ACTIVE flag follows its enable bit after two cycles of HCLK and two
//!   of the processing clock, and so does a new gain. The pulse of TRGO is as
//!   long.
//! - A trigger starts or stops what it is for two cycles of the processing
//!   clock later.
//! - NBDIS counts with each start of an acquisition in the window mode too, as
//!   figure 376 has it.
//! - A sample is in ADF_DFLT0DR as soon as it is in the FIFO, without the wait
//!   states of section 40.4.11. It is 16 bits wide at the upper half-word.
//! - The sound detector takes the samples that are not discarded. It computes
//!   the noise level of its learning phase in all modes, and has 16 bits below
//!   the point for it.
//! - With DETCFG clear, the detector's event is the start of a detection, as
//!   section 40.4.10 has it. The description of the bit has MONITOR instead.
//! - CCK0 and CCK1 are high for half of their period, also with an odd divider.
// TODO: measure these on hardware.
//!
//! Not modelled, and a fault: a clock on the pin AUDIOCLK, an enable bit that
//! changes before its ACTIVE flag has followed it, a block of the ADF enabled
//! without the processing clock, and a change of HCLK while the ADF runs from
//! it.

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::dmamux::Requests;
use crate::gate::{self, Gate, Hold, InStop};
use crate::trigger::{Input, Triggers};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

mod chain;
mod filter;
mod sad;
mod serial;

use filter::{Filter, Mode};
use sad::Sad;
use serial::Serial;

pub mod reg {
    pub const GCR: u32 = 0x00;
    pub const CKGCR: u32 = 0x04;
    /// The registers of interface and filter 0.
    pub const SITFCR: u32 = 0x80;
    pub const BSMXCR: u32 = 0x84;
    pub const DFLTCR: u32 = 0x88;
    pub const DFLTCICR: u32 = 0x8C;
    pub const DFLTRSFR: u32 = 0x90;
    pub const DLYCR: u32 = 0xA4;
    pub const DFLTIER: u32 = 0xAC;
    pub const DFLTISR: u32 = 0xB0;
    pub const SADCR: u32 = 0xB8;
    pub const SADCFGR: u32 = 0xBC;
    pub const SADSDLVR: u32 = 0xC0;
    pub const SADANLVR: u32 = 0xC4;
    pub const DFLTDR: u32 = 0xF0;
}

/// The bit of every ACTIVE flag, and of SKPBF.
pub const ACTIVE: u32 = 1 << 31;

// MDF_GCR, section 40.8.1.
const TRGO: u32 = 1 << 0;

// MDF_CKGCR, section 40.8.2.
pub const CKGDEN: u32 = 1 << 0;
pub const CCK0EN: u32 = 1 << 1;
pub const CCK1EN: u32 = 1 << 2;
pub const CKGMOD: u32 = 1 << 4;
pub const CCK0DIR: u32 = 1 << 5;
pub const CCK1DIR: u32 = 1 << 6;
pub const TRGSENS: u32 = 1 << 8;
pub const TRGSRC: u32 = 0b1111 << 12;
pub const CCKDIV: u32 = 0b1111 << 16;
pub const PROCDIV: u32 = 0x7F << 24;
const CKGCR_LIVE: u32 = CKGDEN | CCK0EN | CCK1EN;
const CKGCR_BITS: u32 =
    PROCDIV | CCKDIV | TRGSRC | TRGSENS | CCK1DIR | CCK0DIR | CKGMOD | CKGCR_LIVE;

const BY: &str = "an ADF";
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The signal of the trigger output of an ADF, and that of its sound
/// detection.
pub const TRGO_SIGNAL: &str = "ADF1_TRGO";
pub const DETECTION_SIGNAL: &str = "ADF1_SAD_DET";

/// The inputs of the trigger multiplexers by TRGSRC: table 391.
const TRIGGERS: &[(u32, Input)] = &[(0, Input::Signal(TRGO_SIGNAL)), (2, Input::Exti(15))];

/// The signals of the model of the ADF.
pub const SIGNALS: &[(&str, Direction)] =
    &[("CCK0", Direction::Both), ("CCK1", Direction::Both), ("SDI0", Direction::In)];

/// The registers the model has, for the description's tests.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "GCR", offset: reg::GCR, reset: Some(0) },
    ModelledRegister { name: "CKGCR", offset: reg::CKGCR, reset: Some(0) },
    ModelledRegister { name: "SITF0CR", offset: reg::SITFCR, reset: Some(0x1F00) },
    ModelledRegister { name: "BSMX0CR", offset: reg::BSMXCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0CR", offset: reg::DFLTCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0CICR", offset: reg::DFLTCICR, reset: Some(0) },
    ModelledRegister { name: "DFLT0RSFR", offset: reg::DFLTRSFR, reset: Some(0) },
    ModelledRegister { name: "DLY0CR", offset: reg::DLYCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0IER", offset: reg::DFLTIER, reset: Some(0) },
    ModelledRegister { name: "DFLT0ISR", offset: reg::DFLTISR, reset: Some(0) },
    ModelledRegister { name: "SADCR", offset: reg::SADCR, reset: Some(0) },
    ModelledRegister { name: "SADCFGR", offset: reg::SADCFGR, reset: Some(0) },
    ModelledRegister { name: "SADSDLVR", offset: reg::SADSDLVR, reset: Some(0) },
    ModelledRegister { name: "SADANLVR", offset: reg::SADANLVR, reset: Some(0) },
    ModelledRegister { name: "DFLT0DR", offset: reg::DFLTDR, reset: None },
];

const RESERVED: &str = "setting a reserved bit in an ADF register";

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The value of `field` in `register`.
fn field(register: u32, field: u32) -> u32 {
    (register & field) >> field.trailing_zeros()
}

/// `new` for a register with the value `old`, of whose bits only `live` may
/// change while what it is for is active: section 40.4.13.
fn protected(old: u32, new: u32, live: u32, is_active: bool) -> u32 {
    if is_active { old & !live | new & live } else { new }
}

/// An enable bit, and the ACTIVE flag that follows it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Enable {
    is_on: bool,
    is_active: bool,
    /// The cycle at which the flag follows.
    due: Option<u64>,
}

impl Enable {
    fn is_active(self) -> bool {
        self.is_active
    }

    /// Whether neither the bit nor the flag is set.
    fn is_off(self) -> bool {
        !self.is_on && !self.is_active
    }

    fn due(self) -> Option<u64> {
        self.due
    }

    fn flag(self) -> u32 {
        if self.is_active { ACTIVE } else { 0 }
    }

    /// Write the bit, whose flag follows at the cycle `at`. Returns whether the
    /// bit changed.
    fn write(&mut self, is_on: bool, at: u64) -> Result<bool, PeripheralFault> {
        if is_on == self.is_on {
            return Ok(false);
        }
        if self.due.is_some() {
            return refused(
                "a change of an enable bit of an ADF before its ACTIVE flag has followed the last",
            );
        }
        (self.is_on, self.due) = (is_on, Some(at));
        Ok(true)
    }

    /// Have the flag follow if that is due by `cycle`, and return it if it did.
    fn take(&mut self, cycle: u64) -> Option<bool> {
        self.due.take_if(|due| *due <= cycle)?;
        self.is_active = self.is_on;
        Some(self.is_on)
    }
}

/// A clock pin, CCK0 or CCK1.
#[derive(Clone)]
struct ClockPin {
    driver: DriverId,
    out: NetId,
    input: NetId,
    /// The cycle of its first rising edge, while it has the clock.
    since: Option<u64>,
}

/// The registers, and what the blocks know.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was told last.
    told: Hold,
    in_stop: InStop,
    irq: u32,
    requests: Requests<1>,
    ckgcr: u32,
    clock: Enable,
    /// The cycle from which the dividers of the processing clock count.
    clock_since: u64,
    /// The same for that of the clock on the pins, once it has started.
    pins_since: Option<u64>,
    /// The cycle at which a trigger starts that.
    pins_start_at: Option<u64>,
    pins: [ClockPin; 2],
    /// The trigger of CKGEN, and those that start the filter and end its
    /// window.
    triggers: [Triggers; 3],
    trgo: DriverId,
    /// When the pulse of TRGO ends.
    trgo_until: Option<u64>,
    serial: Serial,
    filter: Filter,
    sad: Sad,
    /// What ADF_SADSDLVR and ADF_SADANLVR show.
    levels: [u32; 2],
    detection: DriverId,
    /// What that is driven with.
    detects: bool,
}

/// Add an ADF.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("an ADF has an interrupt") };
    let pins = ["CCK0", "CCK1"].map(|pin| {
        let signal = format!("{name}_{pin}");
        let (out, input) = (cx.signal(&signal), cx.signal(&input_signal(&signal)));
        ClockPin { driver: cx.sim.driver_add(out, INTERNAL), out, input, since: None }
    });
    let triggers = [0, 1, 2].map(|index| {
        // A key of its own for the lines of EXTI that each is on.
        Triggers::new(description.base + index, BY, TRIGGERS, cx)
    });
    let [trgo, detection] = [TRGO_SIGNAL, DETECTION_SIGNAL].map(|signal| {
        let net = cx.signal(signal);
        cx.sim.driver_add(net, INTERNAL)
    });
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        told: Hold::Idle,
        in_stop: InStop::default(),
        irq,
        requests: Requests::named(name, ["FLT0"], cx),
        ckgcr: 0,
        clock: Enable::default(),
        clock_since: 0,
        pins_since: None,
        pins_start_at: None,
        pins,
        triggers,
        trgo,
        trgo_until: None,
        serial: Serial::new(cx.signal(&format!("{name}_SDI0"))),
        filter: Filter::default(),
        sad: Sad::default(),
        levels: [0; 2],
        detection,
        detects: false,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, serial::behaviour));
}

impl Regs {
    // ---- the clocks ----

    /// The cycles of the kernel clock in one of the processing clock.
    fn divider(&self) -> u64 {
        u64::from(field(self.ckgcr, PROCDIV)) + 1
    }

    /// The same in one of the clock on the pins.
    fn pins_divider(&self) -> u64 {
        self.divider() * (u64::from(field(self.ckgcr, CCKDIV)) + 1)
    }

    /// The cycle two cycles of the processing clock after its first edge at or
    /// after `cycle`.
    fn processed(&self, cycle: u64) -> u64 {
        let edges = cycle.saturating_sub(self.clock_since).next_multiple_of(self.divider());
        self.clock_since + edges + 2 * self.divider()
    }

    /// When something that is written now arrives at the processing clock: "two
    /// periods of AHB clock and two periods of adf_proc_ck".
    fn synchronised(&self, cx: &BusCx) -> u64 {
        let hclk = cx.shared::<Shared>().clocks.hclk();
        let time = cx.time() + Time::from_ps(2_000_000_000_000 / hclk);
        self.processed(cx.clock.edge_at_or_after(time))
    }

    /// Do what is due by the cycle being processed. Returns the next cycle at
    /// which something is.
    fn catch_up(&mut self, cx: &mut BusCx) -> Option<u64> {
        let now = cx.cycle;
        let is_due = |at: &mut Option<u64>| at.take_if(|at| *at <= now).is_some();
        self.clock.take(now);
        if is_due(&mut self.pins_start_at) {
            self.pins_since = Some(now);
        }
        if is_due(&mut self.trgo_until) {
            cx.drive(self.trgo, Drive::Low);
        }
        if let Some(is_active) = self.serial.enable.take(now) {
            self.serial.is_silent = false;
            if is_active && self.serial.has_absence() {
                self.silence(true);
            }
        }
        if self.sad.enable.take(now).is_some() {
            self.sad.start();
        }
        let is_on = self.filter.enable.take(now) == Some(true);
        if is_on && matches!(self.filter.mode(), Mode::Continuous | Mode::Single) {
            self.filter.start();
        }
        if let Some((code, _)) = self.filter.scale.take_if(|(_, at)| *at <= now) {
            self.filter.cicr = self.filter.cicr & !filter::SCALE | code;
        }
        if let Some((_, sample)) = self.filter.reshaping.take_if(|(until, _)| *until <= now)
            && let Some(sample) = sample
        {
            let sample = self.filter.finish(sample);
            self.sample_take(sample);
        }
        if is_due(&mut self.filter.starts_at) && !self.filter.runs {
            self.filter.start();
        }
        if is_due(&mut self.filter.ends_at) {
            self.filter.end();
        }
        self.note(cx);
        let enables = [self.clock, self.serial.enable, self.sad.enable].map(Enable::due);
        let own = [self.pins_start_at, self.trgo_until, self.filter.due()];
        enables.into_iter().chain(own).flatten().min()
    }

    /// Act on what a write or a block has changed: drive what comes from it,
    /// and tell the gate what the ADF needs.
    fn note(&mut self, cx: &mut BusCx) {
        let level = self.filter.requests_follow();
        for (driver, drive) in self.requests.changes([level]) {
            cx.drive(driver, drive);
        }
        let detects = self.sad.enable.is_active() && self.sad.state == sad::State::Detect;
        if std::mem::replace(&mut self.detects, detects) != detects {
            cx.drive(self.detection, if detects { Drive::High } else { Drive::Low });
        }
        let is_on = !self.clock.is_off() || self.pins.iter().any(|pin| pin.since.is_some());
        let hold = match is_on {
            true => Hold::Unstoppable("stopping the clock of an ADF with CKGDEN set"),
            false => Hold::Idle,
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
        let asks = is_on.then(|| self.in_stop.asks.unwrap_or(cx.time()));
        let told = InStop { works: is_on, asks, ..InStop::default() };
        gate::in_stop_tell(self.gate, &mut self.in_stop, told, cx);
    }

    // ---- the samples ----

    /// Take a bit of the serial interface from its stream at the rising edge of
    /// the clock, or from that at the falling one.
    fn bit_take(&mut self, is_falling: bool, is_high: bool, cx: &mut BusCx) {
        if self.filter.bssel != u32::from(is_falling) {
            return;
        }
        let sample = if is_high { 1 } else { -1 };
        if let Some(sample) = self.filter.push(sample, cx.cycle, self.divider()) {
            self.sample_take(sample);
        }
    }

    /// Take a sample that the filter gives.
    fn sample_take(&mut self, sample: i32) {
        if self.filter.discards() {
            return;
        }
        if matches!(self.filter.mode(), Mode::Single | Mode::TriggeredSingle) {
            self.filter.end();
        }
        if self.sad.enable.is_active()
            && let Some(frame) = self.sad.push(sample)
        {
            // "To refresh this value, SDLVLF must be cleared."
            if self.filter.flags & filter::SDLVLF == 0 {
                self.levels = [self.sad.sound, self.sad.noise()];
            }
            self.filter.flags |= filter::SDLVLF;
            if frame.is_event {
                self.filter.flags |= filter::SDDETF;
            }
        }
        if self.sad.captures() {
            self.filter.keep(sample);
        }
    }

    /// The serial interface has lost its clock, or has it again.
    fn silence(&mut self, is_silent: bool) {
        self.serial.is_silent = is_silent;
        if is_silent {
            self.filter.flags |= filter::CKABF;
        }
    }

    // ---- the triggers ----

    /// Take the edges of trigger `index` up to now.
    fn trigger_take(&mut self, index: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.triggers[index].take(cx)? {
            return Ok(());
        }
        let at = self.processed(cx.cycle);
        match index {
            0 if self.pins_since.is_none() => {
                self.pins_start_at.get_or_insert(at);
            }
            1 if !self.filter.runs => {
                self.filter.starts_at.get_or_insert(at);
            }
            2 if self.filter.runs || self.filter.starts_at.is_some() => {
                self.filter.ends_at.get_or_insert(at);
            }
            _ => {}
        }
        Ok(())
    }

    /// What TRGSRC and TRGSENS in `register` select. The fields are at the same
    /// places in MDF_CKGCR and MDF_DFLTxCR. For TRGO, "the sensitivity is
    /// forced to falling edge".
    fn trigger_of(register: u32) -> (u32, bool) {
        let source = field(register, TRGSRC);
        (source, source == 0 || register & TRGSENS != 0)
    }

    // ---- the registers ----

    fn ckgcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CKGCR_BITS | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let value = value & !ACTIVE;
        let value = protected(self.ckgcr, value, CKGCR_LIVE, self.clock.is_active());
        for (enable, direction) in [(CCK0EN, CCK0DIR), (CCK1EN, CCK1DIR)] {
            if value & enable != 0 && value & direction == 0 {
                return undefined("the clock of an ADF on a pin that is an input (CCKyDIR)");
            }
        }
        let is_on = value & CKGDEN != 0;
        let is_used = ![self.serial.enable, self.filter.enable, self.sad.enable]
            .into_iter()
            .all(Enable::is_off);
        if !is_on && is_used {
            return undefined("clearing CKGDEN of an ADF with its interface, filter or SAD active");
        }
        let was_on = self.ckgcr & CKGDEN != 0;
        if is_on && !was_on && self.clock.is_off() {
            self.clock_since = cx.cycle;
        }
        // The flag goes down by the clock of before.
        let at = self.synchronised(cx);
        self.clock.write(is_on, at)?;
        self.ckgcr = value;
        if is_on && !was_on {
            self.clock.due = Some(self.synchronised(cx));
            self.clock_start(cx)?;
        } else if !is_on {
            (self.pins_since, self.pins_start_at) = (None, None);
            self.triggers[0].select(None, cx)?;
        }
        for (enable, pin) in [(CCK0EN, 0), (CCK1EN, 1)] {
            if value & enable != 0 {
                // DS14216 rev 5 table 120: fCCKO.
                let hz = cx.clock.hz() / self.pins_divider();
                self.frequency_check(self.pins[pin].out, hz, 25_000_000, cx);
            }
        }
        Ok(())
    }

    /// CKGDEN is set.
    fn clock_start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let hclk = cx.shared::<Shared>().clocks.hclk();
        if hclk * self.divider() < cx.clock.hz() {
            return undefined(
                "an ADF with a processing clock faster than HCLK (RM0456 rev 7 table 393)",
            );
        }
        if self.ckgcr & CKGMOD == 0 {
            self.pins_since = Some(self.clock_since);
            return Ok(());
        }
        let (source, falling) = Regs::trigger_of(self.ckgcr);
        // "000x: TRGO selected".
        let source = if source == 1 { 0 } else { source };
        self.triggers[0].select(Some((source, falling || source == 0)), cx)
    }

    fn frequency_check(&self, net: NetId, hz: u64, fastest: u64, cx: &mut BusCx) {
        if hz > fastest {
            cx.report(Finding::clock_frequency(net, cx.time(), BY));
        }
    }

    /// Refuse to set an enable bit without the processing clock.
    fn clock_check(&self) -> Result<(), PeripheralFault> {
        if self.ckgcr & CKGDEN == 0 {
            return undefined("enabling a block of an ADF without its processing clock (CKGDEN)");
        }
        Ok(())
    }

    fn sitfcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(serial::SITFCR_BITS | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let is_active = self.serial.enable.is_active();
        let value = protected(self.serial.cr, value & !ACTIVE, serial::SITFEN, is_active);
        let is_on = value & serial::SITFEN != 0;
        if self.serial.enable.write(is_on, self.synchronised(cx))? && is_on {
            self.clock_check()?;
            let pin = serial::check(value, self.ckgcr)?;
            if let Some(pin) = pin.filter(|_| field(value, serial::SITFMOD) == 0) {
                // DS14216 rev 5 table 120: fCCKOLF.
                let hz = cx.clock.hz() / self.pins_divider();
                self.frequency_check(self.pins[pin].out, hz, 5_000_000, cx);
            }
        }
        self.serial.cr = value;
        Ok(())
    }

    fn dfltcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(filter::CR_BITS | filter::DFLTRUN | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let was_on = self.filter.enable.is_on;
        let is_on = value & filter::DFLTEN != 0;
        self.filter.enable.write(is_on, self.synchronised(cx))?;
        if !self.filter.enable.is_active() {
            self.filter.cr = value & filter::CR_BITS & !filter::DFLTEN;
        }
        if !is_on {
            self.filter.reset();
            self.triggers[1].select(None, cx)?;
            return self.triggers[2].select(None, cx);
        }
        let mode = self.filter.mode();
        if was_on {
            // "To trigger a new acquisition, the application must: [...] Set
            // again DFLTEN to 1."
            if mode == Mode::Single && self.filter.enable.is_active() && !self.filter.runs {
                let at = self.synchronised(cx);
                self.filter.starts_at.get_or_insert(at);
            }
            return Ok(());
        }
        self.clock_check()?;
        self.filter.check()?;
        let (source, falling) = Regs::trigger_of(self.filter.cr);
        if matches!(mode, Mode::TriggeredContinuous | Mode::TriggeredSingle | Mode::Window) {
            self.triggers[1].select(Some((source, falling)), cx)?;
        }
        if mode == Mode::Window {
            self.triggers[2].select(Some((source, !falling)), cx)?;
        }
        Ok(())
    }

    fn cicr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !filter::CICR_BITS != 0 {
            return refused(RESERVED);
        }
        Filter::scale_check(value)?;
        if !self.filter.enable.is_active() {
            self.filter.cicr = value;
            return Ok(());
        }
        let code = value & filter::SCALE;
        // "If the application attempts to write a new gain value while the
        // previous one is not yet applied, this new gain value is ignored."
        if code != self.filter.cicr & filter::SCALE && self.filter.scale.is_none() {
            self.filter.scale = Some((code, self.synchronised(cx)));
        }
        Ok(())
    }

    fn sadcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(sad::SADCR_BITS | SADST | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let is_active = self.sad.enable.is_active();
        let value = protected(self.sad.cr, value & sad::SADCR_BITS, sad::SADEN, is_active);
        let is_on = value & sad::SADEN != 0;
        if self.sad.enable.write(is_on, self.synchronised(cx))? && is_on {
            self.clock_check()?;
            if value & sad::HYSTEN != 0 && field(value, sad::SADMOD) > 1 {
                return undefined("the hysteresis of a SAD with SADMOD at 1x (ADF_SADCR HYSTEN)");
            }
            if field(self.sad.cfgr, sad::SNTHR) > 9 {
                return undefined("a reserved threshold of a SAD (ADF_SADCFGR SNTHR)");
            }
        }
        self.sad.cr = value;
        Ok(())
    }

    /// What a write to one half of a register leaves in the other.
    fn half_kept(&self, offset: u32) -> u32 {
        let enable = self.filter.enable.is_on && offset == reg::DFLTCR;
        self.register(offset).unwrap_or(0) | u32::from(enable)
    }

    /// What a register reads as, but for ADF_DFLT0DR.
    fn register(&self, offset: u32) -> Option<u32> {
        let (filter, sad) = (&self.filter, &self.sad);
        Some(match offset {
            reg::GCR => u32::from(self.trgo_until.is_some()),
            reg::CKGCR => self.ckgcr | self.clock.flag(),
            reg::SITFCR => self.serial.cr | self.serial.enable.flag(),
            reg::BSMXCR => filter.bssel | filter.enable.flag(),
            reg::DFLTCR => {
                filter.cr | filter.enable.flag() | if filter.runs { filter::DFLTRUN } else { 0 }
            }
            reg::DFLTCICR => filter.cicr,
            reg::DFLTRSFR => filter.rsfr,
            reg::DLYCR => filter.skpdly | if filter.skips > 0 { ACTIVE } else { 0 },
            reg::DFLTIER => filter.ier,
            reg::DFLTISR => filter.isr(),
            reg::SADCR => sad.cr | (sad.state as u32) << 4 | sad.enable.flag(),
            reg::SADCFGR => sad.cfgr,
            reg::SADSDLVR => self.levels[0],
            reg::SADANLVR => self.levels[1],
            _ => return None,
        })
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let is_active = self.filter.enable.is_active();
        let reserved = |bits: u32| value & !bits != 0;
        match offset {
            reg::GCR if reserved(TRGO) => return refused(RESERVED),
            reg::GCR => {
                // "Write 0 has no effect."
                if value & TRGO != 0 && self.trgo_until.is_none() {
                    self.clock_check()?;
                    self.trgo_until = Some(self.synchronised(cx));
                    cx.drive(self.trgo, Drive::High);
                }
            }
            reg::CKGCR => return self.ckgcr_write(value, cx),
            reg::SITFCR => return self.sitfcr_write(value, cx),
            reg::BSMXCR => {
                if reserved(filter::BSSEL | ACTIVE) {
                    return refused(RESERVED);
                }
                let value = protected(self.filter.bssel, value & !ACTIVE, 0, is_active);
                if value > 1 {
                    return undefined("a reserved bitstream of an ADF (ADF_BSMX0CR BSSEL)");
                }
                self.filter.bssel = value;
            }
            reg::DFLTCR => return self.dfltcr_write(value, cx),
            reg::DFLTCICR => return self.cicr_write(value, cx),
            reg::DFLTRSFR if reserved(filter::RSFR_BITS) => return refused(RESERVED),
            reg::DFLTRSFR => self.filter.rsfr = protected(self.filter.rsfr, value, 0, is_active),
            reg::DLYCR if reserved(filter::SKPDLY | ACTIVE) => return refused(RESERVED),
            reg::DLYCR => {
                if self.filter.skips == 0 {
                    self.filter.skpdly = value & !ACTIVE;
                    self.filter.skips = self.filter.skpdly;
                }
            }
            reg::DFLTIER if reserved(FLAGS | filter::FTHF) => return refused(RESERVED),
            reg::DFLTIER => self.filter.ier = value,
            reg::DFLTISR => {
                self.filter.flags &= !value;
                // "If no clock transition is detected on the serial interface,
                // the hardware immediately sets the CKABF flag to 1."
                let is_silent = self.serial.is_silent;
                self.silence(is_silent);
            }
            reg::SADCR => return self.sadcr_write(value, cx),
            reg::SADCFGR if reserved(sad::SADCFGR_BITS) => return refused(RESERVED),
            reg::SADCFGR => {
                let is_active = self.sad.enable.is_active();
                self.sad.cfgr = protected(self.sad.cfgr, value, 0, is_active);
            }
            // Read-only.
            reg::SADSDLVR | reg::SADANLVR | reg::DFLTDR => {}
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn offset(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an ADF with its clock disabled in RCC");
        }
        // "All the ADF registers must be accessed either in word (32-bit) or
        // half-word (16-bit) formats" (section 40.8).
        if size == Size::Byte {
            return undefined("an access to a register of an ADF that is of a byte");
        }
        Ok(addr - self.base)
    }

    /// Take a sample from the FIFO.
    fn sample_read(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
        if offset == reg::DFLTDR && size == Size::Half {
            return undefined("a read of the lower half-word of ADF_DFLT0DR");
        }
        let Some(sample) = self.filter.fifo.pop_front() else {
            return undefined("a read of ADF_DFLT0DR without a sample");
        };
        let value = (sample << 8) as u32;
        Ok(if size == Size::Half { value >> 16 } else { value })
    }
}

/// SADST in ADF_SADCR, which is read-only.
const SADST: u32 = 0b11 << 4;
/// The flags that software clears in ADF_DFLT0ISR.
const FLAGS: u32 =
    filter::SDLVLF | filter::SDDETF | filter::RFOVRF | filter::CKABF | filter::SATF | filter::DOVRF;

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, size, cx)?;
        let (word, shift) = (offset & !0b11, 8 * (offset & 0b11));
        if word == reg::DFLTDR {
            let value = self.sample_read(offset, size)?;
            self.note(cx);
            return Ok(value);
        }
        let value = self.register(word).ok_or_else(|| self.names.no_model(word))?;
        Ok(if size == Size::Half { value >> shift & 0xFFFF } else { value })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        let offset = self.offset(addr, size, cx)?;
        let (word, shift) = (offset & !0b11, 8 * (offset & 0b11));
        let value = if size == Size::Half {
            // The other half stays as it is. A flag there is not cleared.
            let kept = if word == reg::DFLTISR { 0 } else { self.half_kept(word) };
            kept & !(0xFFFF << shift) | value << shift
        } else {
            value
        };
        self.register_write(word, value, cx)?;
        self.note(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// Section 40.6.
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.filter.isr() & self.filter.ier != 0) << self.irq
    }

    fn sleep(&mut self, _: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        // RCC refuses a Stop mode in which the ADF cannot work.
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let gates = &mut cx.shared_mut::<Shared>().gates;
        gates.hold_set(self.gate, Hold::Idle);
        gates.in_stop_set(self.gate, InStop::default());
        for trigger in &mut self.triggers {
            trigger.select(None, cx)?;
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
