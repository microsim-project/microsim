//! The ADC: reference manual V1.9 ("RM") chapter 9. Its limits are in datasheet
//! V1.8 ("DS") section 3.3.14.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function waits for the triggers and for the
//! next step of the conversion under way, a [`Job`]. The job is in the
//! registers, as firmware and triggers can end it at any time.
//!
//! Power and clock: ADON switches the ADC on. A conversion within the tSTAB, 7
//! µs, that it then takes to stabilise is a finding (section 9.2.2). ADCCLK is
//! HCLK divided by 2 to 128, as RCC_CFGR0's ADCPRE has it: see
//! [`prescaler`]. One outside the 1 to 24 MHz of DS table 3-23, which has 12
//! MHz at most with VDD below 4.5 V, and 6 MHz below 3.2 V, is a finding.
//!
//! Conversions (section 9.2.4): a start converts the channel of SQ1 in
//! ADC_RSQR3, or with SCAN those of SQ1 to the one that L gives. Each is
//! sampled for the 3 to 241 cycles of ADCCLK that its field in ADC_SAMPTRx
//! selects, and converted in 11 more. CONT repeats that until it or ADON is
//! cleared. DISCEN has each start convert the next DISCNUM + 1 channels of the
//! sequence, fewer at its end. STRT rises as a conversion starts. Everything
//! happens at an edge of HCLK.
// TODO: measure on hardware how long after a start the sampling begins (the
// model: at once).
//!
//! EOC rises after the last conversion of the sequence, and also after that of
//! the injected group. Reading ADC_RDATAR clears it, and so does writing 0 to
//! it. A result replaces the last one in ADC_RDATAR whether that was read or
//! not, and no flag tells.
//!
//! Starts of the regular sequence:
//!
//! - SWSTART with EXTSEL at 111. EXTTRIG need not be set, as ch32fun's examples
//!   leave it clear.
//! - a write of ADC_CTLR2 with ADON set that changes nothing (section 9.3.3)
//! - with EXTTRIG, a rising edge of the trigger that EXTSEL selects (table 9-3)
//!
//! A trigger is TRGO of a timer, one of its "CCx events" or a pin, which AFIO
//! selects. The model takes the event to be a rising edge of the output OCx,
//! after CCxP, which is 0 while CCxE is clear, as with an STM32F4. ADC_DLYR
//! delays the triggers of one of the two groups by cycles of ADCCLK.
//!
//! The result is the nearest code to 1024 × V / VDD, at most 1023. V is the
//! voltage of the pin's net as the sampling ends, whatever the mode of its
//! GPIO. A floating pin, or one at a voltage that nobody knows, is a finding,
//! and leaves ADC_RDATAR without a defined value. Channel 8 is the reference
//! VREFINT, and channel 9 the part of VDD that CALVOL selects. ALIGN puts the
//! result at the upper end of the half-word (tables 9-1 and 9-2).
//!
//! DMA (section 9.2.2): with the bit DMA, each regular result requests a read
//! of ADC_RDATAR on the signal `<name>_DMA`.
//!
//! Injected conversions (section 9.2.4): JSWSTART with JEXTSEL at 111, or with
//! JEXTTRIG the trigger that JEXTSEL selects, has the group of ADC_ISQR
//! converted, up to JSQ4, or one channel for each start with JDISCEN. That
//! resets a regular conversion under way, which starts again after the group. A
//! regular start in the meantime waits for the group's end. With JAUTO, the
//! group follows each regular sequence instead. With CONT, a group that is
//! started repeats, which ch32fun's example adc_injection counts on. The
//! results go to ADC_IDATAR1 and on, each less its ADC_IOFRx, as signed values.
//! JEOC rises after the last, and JSTRT as the group starts. To go from one
//! group to the other takes two cycles of ADCCLK with the prescaler at 2, and
//! one with another.
// Section 9.2.4 has one cycle for a prescaler of "4 to 8", and nothing for one
// above that.
//!
//! The analog watchdog (section 9.2.5) sets AWD for a result below LT or above
//! HT, of the channels that table 9-6 has it guard. It compares the result
//! before ALIGN and ADC_IOFRx change it, with the thresholds that were set as
//! the conversion began (section 9.3.7).
//!
//! Calibration (section 9.2.2): RSTCAL and CAL stay set for a while. No
//! document says for how long, so the model has times that make firmware wait.
//! CAL leaves its code in ADC_RDATAR, which is without a defined value then.
//! The model's ADC has no error, so nothing else changes, and the model does
//! not check that firmware calibrates. One within two cycles of ADCCLK of ADON
//! is a finding.
//!
//! What the documents rule out or leave open is a fault:
//!
//! - a start of a group during its own conversions, or while the injected group
//!   interrupts the sequence, a start in the write that sets ADON, and SWSTART
//!   or JSWSTART with another trigger selected, with ADON clear, or both at
//!   once
//! - a software start of the group that ADC_DLYR delays
//! - a start with VDD below the 2.8 V of DS table 3-23
//! - the modes that table 9-5 does not have: DISCEN or JDISCEN with CONT,
//!   without SCAN but with a longer sequence, or with each other, and JAUTO
//!   with either, without SCAN, or with a start of its own for the injected
//!   group
//! - the injected group with CONT while it would keep the regular sequence
//!   waiting for ever
//! - a result that raises AWD with AWDIE and SCAN set and conversions left:
//!   "this interrupt will abort the scan", and section 9.3.2 does not say how
//! - during a conversion, a change of the sequences, of the prescaler, of the
//!   alignment and of the kind of sequence, and of the sampling time of the
//!   channel being sampled (section 9.3.4)
//! - stopping the ADC's clock in RCC during a conversion or a calibration
//! - a calibration during a conversion, a start during a calibration, and
//!   either of RSTCAL and CAL with ADON clear, with the other, or cleared by
//!   software
//! - channel 9 with CALVOL at an invalid value
//! - the reserved triggers and channels, and accesses other than words, but for
//!   reads of half a result
// Section 9.2.2 has a change of ADC_RSQRx or ADC_ISQR in a conversion send "a
// new start signal". RM0383 rev 4 section 11.3.3 says the same of the
// STM32F411, whose ADC then waits for the next trigger (ES0287 rev 6 section
// 2.4.1). TODO: measure on hardware what the faults above ask for, what a "CCx
// event" is, how long RSTCAL and CAL stay set, and whether the end of a
// calibration sets EOC or requests the DMA.

use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Change, Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_stm32::adc::{code, defined, hasty, volts};
use microsim_stm32::exti::{Seen, Source};
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::timer::trigger_output_of;
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared, dmamux,
};

use crate::rcc::ADC_PRESCALER;

pub mod reg {
    pub const STATR: u32 = 0x00;
    pub const CTLR1: u32 = 0x04;
    pub const CTLR2: u32 = 0x08;
    /// ADC_SAMPTR1, for channels from 10 on, and ADC_SAMPTR2, for channels 0 to
    /// 9.
    pub const SAMPTR: [u32; 2] = [0x0C, 0x10];
    pub const IOFR: [u32; 4] = [0x14, 0x18, 0x1C, 0x20];
    pub const WDHTR: u32 = 0x24;
    pub const WDLTR: u32 = 0x28;
    /// ADC_RSQR1, with L and the last four conversions of the sequence, to
    /// ADC_RSQR3, with the first six.
    pub const RSQR: [u32; 3] = [0x2C, 0x30, 0x34];
    pub const ISQR: u32 = 0x38;
    pub const IDATAR: [u32; 4] = [0x3C, 0x40, 0x44, 0x48];
    pub const RDATAR: u32 = 0x4C;
    pub const DLYR: u32 = 0x50;
}

// ADC_STATR, section 9.3.1.
pub const AWD: u32 = 1 << 0;
pub const EOC: u32 = 1 << 1;
pub const JEOC: u32 = 1 << 2;
pub const JSTRT: u32 = 1 << 3;
pub const STRT: u32 = 1 << 4;

// ADC_CTLR1, section 9.3.2.
pub const AWDCH: u32 = 0x1F;
pub const EOCIE: u32 = 1 << 5;
pub const AWDIE: u32 = 1 << 6;
pub const JEOCIE: u32 = 1 << 7;
pub const SCAN: u32 = 1 << 8;
pub const AWDSGL: u32 = 1 << 9;
pub const JAUTO: u32 = 1 << 10;
pub const DISCEN: u32 = 1 << 11;
pub const JDISCEN: u32 = 1 << 12;
pub const DISCNUM: u32 = 0b111 << 13;
pub const JAWDEN: u32 = 1 << 22;
pub const AWDEN: u32 = 1 << 23;
pub const CALVOL: u32 = 0b11 << 25;
const CTLR1_BITS: u32 = 0xFFFF | JAWDEN | AWDEN | CALVOL;
const CTLR1_RESET: u32 = 0b01 << 25;
/// Those that may not change during a conversion.
const CTLR1_FIXED: u32 = SCAN | JAUTO | DISCEN | JDISCEN | DISCNUM;

// ADC_CTLR2, section 9.3.3.
pub const ADON: u32 = 1 << 0;
pub const CONT: u32 = 1 << 1;
pub const CAL: u32 = 1 << 2;
pub const RSTCAL: u32 = 1 << 3;
pub const DMA: u32 = 1 << 8;
pub const ALIGN: u32 = 1 << 11;
pub const JEXTSEL: u32 = 0b111 << 12;
pub const JEXTTRIG: u32 = 1 << 15;
pub const EXTSEL: u32 = 0b111 << 17;
pub const EXTTRIG: u32 = 1 << 20;
pub const JSWSTART: u32 = 1 << 21;
pub const SWSTART: u32 = 1 << 22;
/// Those that software sets and hardware clears.
const COMMANDS: u32 = CAL | RSTCAL | SWSTART | JSWSTART;
const CTLR2_BITS: u32 =
    ADON | CONT | DMA | ALIGN | JEXTSEL | JEXTTRIG | EXTSEL | EXTTRIG | COMMANDS;

/// L in ADC_RSQR1, section 9.3.9.
pub const L: u32 = 0xF << 20;
/// JL in ADC_ISQR, section 9.3.12.
pub const JL: u32 = 0b11 << 20;

// ADC_DLYR, section 9.3.15.
pub const DLYVLU: u32 = 0x1FF;
pub const DLYSRC: u32 = 1 << 9;

/// The pins of channels 0 to 7. DS table 2-1.
pub const PINS: [(char, usize); 8] =
    [('A', 2), ('A', 1), ('C', 4), ('D', 2), ('D', 3), ('D', 5), ('D', 6), ('D', 4)];

/// The channels inside the chip, section 9.2.2: Vref and Vcal.
const VREF: usize = 8;
const VCAL: usize = 9;

/// The cycles of ADCCLK for which SMPx has a channel sampled. Section 9.3.4.
const SAMPLING: [u64; 8] = [3, 9, 15, 30, 43, 57, 73, 241];

/// The cycles of ADCCLK from the end of the sampling to the result. Section
/// 9.2.2.
const CONVERTING: u64 = 11;

/// The cycles of ADCCLK for which RSTCAL and CAL stay set.
// TODO: measure on hardware. No document gives them.
const RESETTING: u64 = 4;
const CALIBRATING: u64 = 100;

/// The bits of a result.
const BITS: u32 = 10;
/// The registers of ten bits.
const TEN_BITS: u32 = 0x3FF;

/// What reads the pins, for the findings.
const BY: &str = "an ADC input";
const BY_TRIGGER: &str = "the ADC's trigger, a pin";

/// The registers of table 9-7.
pub const REGISTERS: &[ModelledRegister] = &{
    const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
        ModelledRegister { name, offset, reset: Some(reset) }
    }
    [
        register("STATR", reg::STATR, 0),
        register("CTLR1", reg::CTLR1, CTLR1_RESET),
        register("CTLR2", reg::CTLR2, 0),
        register("SAMPTR1", reg::SAMPTR[0], 0),
        register("SAMPTR2", reg::SAMPTR[1], 0),
        register("IOFR1", reg::IOFR[0], 0),
        register("IOFR2", reg::IOFR[1], 0),
        register("IOFR3", reg::IOFR[2], 0),
        register("IOFR4", reg::IOFR[3], 0),
        register("WDHTR", reg::WDHTR, 0x3FF),
        register("WDLTR", reg::WDLTR, 0),
        register("RSQR1", reg::RSQR[0], 0),
        register("RSQR2", reg::RSQR[1], 0),
        register("RSQR3", reg::RSQR[2], 0),
        register("ISQR", reg::ISQR, 0),
        register("IDATAR1", reg::IDATAR[0], 0),
        register("IDATAR2", reg::IDATAR[1], 0),
        register("IDATAR3", reg::IDATAR[2], 0),
        register("IDATAR4", reg::IDATAR[3], 0),
        register("RDATAR", reg::RDATAR, 0),
        register("DLYR", reg::DLYR, 0),
    ]
};

/// The external triggers of the regular sequence and of the injected group.
pub const SIGNALS: &[(&str, Direction)] = &[("AETR", Direction::In), ("AETR2", Direction::In)];

/// The factor that `adcpre`, ADCPRE of RCC_CFGR0, divides HCLK by. Section
/// 3.4.2.
///
/// The section has the bits of its values in the order {13:11,15:14}, but
/// ch32fun's names for them, such as RCC_ADCPRE_DIV4 for 0x4000, have them as
/// they are in the register. That is what the model does.
// TODO: measure on hardware.
fn prescaler(adcpre: u64) -> u64 {
    let first = 2 * (1 + (adcpre >> 3));
    if adcpre & 0b100 == 0 { first } else { first * (2 << (adcpre & 0b11)) }
}

/// Add the ADC, with its DMA request `<name>_DMA`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the ADC has one interrupt") };
    let request = cx.signal(&dmamux::request_of(name, ""));
    let wiring = Wiring {
        // Nothing outside the chip loads the net.
        request: cx.sim.driver_add(request, Electrical::PLACEHOLDER),
        prescaler: ADC_PRESCALER.map(|signal| cx.signal(signal)),
        timers: ["TIM1", "TIM2"].map(|name| {
            let timer = chip.peripherals.iter().find(|peripheral| peripheral.name == name);
            Timer {
                base: timer.expect("the ADC's triggers have TIM1 and TIM2").base,
                trgo: cx.signal(&trigger_output_of(name)),
                channels: std::array::from_fn(|i| cx.signal(&format!("{name}_CH{}", i + 1))),
            }
        }),
        pins: ["AETR", "AETR2"].map(|signal| cx.signal(&format!("{name}_{signal}"))),
        rails: cx.sim.rails(cx.sim.component()),
        vrefint: volts(&cx.voltages, "VREFINT"),
        stabilisation: cx.time("tSTAB"),
    };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wiring: Arc::new(wiring),
        statr: 0,
        ctlr1: CTLR1_RESET,
        ctlr2: 0,
        samptr: [0; 2],
        iofr: [0; 4],
        wdhtr: TEN_BITS,
        wdltr: 0,
        rsqr: [0; 3],
        isqr: 0,
        idatar: [Some(0); 4],
        rdatar: Some(0),
        dlyr: 0,
        requesting: false,
        on_since: Time::ZERO,
        calibration: None,
        regular: Group::default(),
        injected: Group::default(),
        waiting: false,
        delayed: None,
        job: None,
        busy: false,
        requested: None,
        interrupted_before: false,
        changed_at: 0,
    };
    cx.add(description, Async::new(regs, behaviour));
}

/// What the ADC is connected to.
#[derive(Debug)]
struct Wiring {
    /// The DMA request.
    request: DriverId,
    /// ADCPRE of RCC_CFGR0.
    prescaler: [NetId; 5],
    /// TIM1 and TIM2.
    timers: [Timer; 2],
    /// The pins that start the regular sequence and the injected group.
    pins: [NetId; 2],
    rails: Option<Rails>,
    /// This chip's VREFINT, in volts.
    vrefint: f64,
    /// tSTAB.
    stabilisation: Time,
}

/// The outputs of a timer that can trigger the ADC.
#[derive(Debug)]
struct Timer {
    base: u32,
    trgo: NetId,
    /// OC1 to OC4.
    channels: [NetId; 4],
}

/// Convert as the starts and the triggers ask.
async fn behaviour(cx: Cx<Regs>) {
    let mut triggers = [Trigger::default(), Trigger::default()];
    loop {
        let (due, nets) = cx.access(|regs, bus| {
            let selected = regs.triggers();
            for (trigger, selected) in triggers.iter_mut().zip(selected) {
                trigger.select(selected, regs, bus);
            }
            (regs.due(), selected.map(|selected| selected.map(|start| regs.net(start))))
        });
        let due = due.map(|cycle| cx.until(cycle));
        let changed = nets.into_iter().flatten().map(|net| cx.changed(net));
        first([cx.written()].into_iter().chain(due).chain(changed)).await;
        cx.access(|regs, bus| {
            // A write may have selected another trigger.
            let now = regs.triggers();
            let [regular, injected]: [bool; 2] = std::array::from_fn(|i| {
                triggers[i].fired(regs, bus) && triggers[i].selected == now[i]
            });
            let result = regs.noting(bus.cycle, |regs| {
                regs.catch_up(bus)?;
                if injected {
                    regs.triggered(true, bus)?;
                }
                if regular { regs.triggered(false, bus) } else { Ok(()) }
            });
            regs.outputs_drive(bus);
            if let Err(fault) = result {
                bus.fault(fault);
            }
        });
    }
}

/// What starts conversions.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Start {
    /// TRGO of TIM1 or TIM2, by the timer's index.
    Trgo(usize),
    /// An output of a timer, by its index and the channel's number.
    Channel(usize, usize),
    /// The pin for the regular sequence or for the injected group.
    Pin(usize),
}

/// The selected trigger, and what was seen of it up to when.
#[derive(Default)]
struct Trigger {
    selected: Option<Start>,
    seen: Option<Seen>,
    until: Time,
}

impl Trigger {
    /// Follow `selected`. A trigger that was not selected before has no edge
    /// yet. A pin at an unclear level is a finding.
    fn select(&mut self, selected: Option<Start>, regs: &Regs, cx: &mut BusCx) {
        if self.selected != selected {
            self.until = cx.time();
            self.seen = selected.map(|start| {
                let source = Source::Signal(regs.net(start));
                level_check(start, source, source.level_at(cx.nets, self.until), self.until, cx);
                Seen::changes(None, cx.nets, source, self.until, self.until).1
            });
        }
        self.selected = selected;
    }

    /// Whether it has risen since the last call.
    fn fired(&mut self, regs: &Regs, cx: &mut BusCx) -> bool {
        let Some(start) = self.selected else { return false };
        let (source, now) = (Source::Signal(regs.net(start)), cx.time());
        let (changes, seen) = Seen::changes(self.seen, cx.nets, source, self.until, now);
        (self.seen, self.until) = (Some(seen), now);
        let mut fired = false;
        for Change { time, from, to } in changes {
            level_check(start, source, to, time, cx);
            // A timer's output that is not driven is 0.
            fired |= to == Level::High && from != Level::High;
        }
        fired
    }
}

/// Report a trigger that is a pin at an unclear `level`.
fn level_check(start: Start, source: Source, level: Level, time: Time, cx: &mut BusCx) {
    if matches!(start, Start::Pin(_))
        && let Some(finding) = Finding::unclear_input(level, source.net(), time, BY_TRIGGER)
    {
        cx.report(finding);
    }
}

/// A group of channels, and how far its sequence is.
#[derive(Clone, Copy, Debug, Default)]
struct Group {
    /// It is being converted, or waits for the other group.
    running: bool,
    /// The place in the sequence of the channel to convert next.
    position: usize,
}

/// A conversion under way.
#[derive(Clone, Copy, Debug)]
struct Job {
    injected: bool,
    channel: usize,
    /// ADC_WDLTR and ADC_WDHTR as it began.
    window: (u32, u32),
    /// The cycles of HCLK in one of ADCCLK as it began.
    adcclk: u64,
    /// The cycles at which its sampling and the conversion end.
    sampled_at: u64,
    done_at: u64,
    /// The result, once it is sampled: None if the voltage is not known.
    code: Option<Option<u16>>,
}

/// The registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Arc<Wiring>,
    statr: u32,
    ctlr1: u32,
    /// ADC_CTLR2 but for [`COMMANDS`].
    ctlr2: u32,
    samptr: [u32; 2],
    iofr: [u32; 4],
    wdhtr: u32,
    wdltr: u32,
    rsqr: [u32; 3],
    isqr: u32,
    /// ADC_IDATARx, for those that hold a defined value.
    idatar: [Option<u16>; 4],
    /// ADC_RDATAR, if it holds a defined value.
    rdatar: Option<u16>,
    dlyr: u32,
    /// The DMA request.
    requesting: bool,
    /// When ADON was set, while it is.
    on_since: Time,
    /// RSTCAL or CAL, while it is set, and the cycle that clears it.
    calibration: Option<(u32, u64)>,
    regular: Group,
    injected: Group,
    /// SWSTART waits for the injected group's end.
    waiting: bool,
    /// The cycle at which a trigger that ADC_DLYR delays starts its group.
    delayed: Option<u64>,
    job: Option<Job>,
    /// RCC knows that the ADC is at work.
    busy: bool,
    /// The level that the DMA request was last driven to.
    requested: Option<bool>,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    interrupted_before: bool,
    changed_at: u64,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

impl Regs {
    /// The cycles of HCLK in one of ADCCLK.
    fn adcclk(&self, cx: &BusCx) -> u64 {
        let bits = self.wiring.prescaler.iter().enumerate();
        let is_set = |&net| u64::from(cx.nets.level(net) == Level::High);
        prescaler(bits.fold(0, |adcpre, (bit, net)| adcpre | is_set(net) << bit))
    }

    /// VDD, which a source holds.
    fn vdd(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(rails.vcc, rails.gnd));
        volts.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for VDD" })
    }

    /// Tell RCC whether the ADC is at work, and so whether its clock can be
    /// stopped.
    fn rcc_tell(&mut self, cx: &mut BusCx) {
        let busy = self.due().is_some();
        if busy != self.busy {
            self.busy = busy;
            let hold = if busy { Hold::Working("an ADC") } else { Hold::Idle };
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    // ---- starts ----

    /// The triggers of the regular sequence and of the injected group, if they
    /// have one.
    fn triggers(&self) -> [Option<Start>; 2] {
        let selected = [regular_trigger(self.ctlr2), injected_trigger(self.ctlr2)];
        selected.map(|start| start.ok().flatten().filter(|_| self.ctlr2 & ADON != 0))
    }

    /// The net of a trigger.
    fn net(&self, start: Start) -> NetId {
        match start {
            Start::Trgo(timer) => self.wiring.timers[timer].trgo,
            Start::Channel(timer, channel) => self.wiring.timers[timer].channels[channel - 1],
            Start::Pin(group) => self.wiring.pins[group],
        }
    }

    /// Tell the timers which of their channels are triggers.
    fn timers_tell(&self, cx: &mut BusCx) {
        let channels = self.triggers().map(|start| match start {
            Some(Start::Channel(timer, channel)) => Some((self.wiring.timers[timer].base, channel)),
            _ => None,
        });
        // Borrowing what is shared to change it has every peripheral polled.
        if cx.shared::<Shared>().adc_channels != channels {
            cx.shared_mut::<Shared>().adc_channels = channels;
        }
    }

    /// Whether ADC_DLYR delays the triggers of the injected group, or of the
    /// regular sequence.
    fn is_delayed(&self, injected: bool) -> bool {
        self.dlyr & DLYVLU != 0 && (self.dlyr & DLYSRC != 0) == injected
    }

    /// A trigger of the injected group or of the regular sequence comes.
    fn triggered(&mut self, injected: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.is_delayed(injected) {
            return self.start(injected, false, cx.cycle, cx);
        }
        if self.delayed.is_some() {
            return undefined("a trigger of the ADC while ADC_DLYR delays the last one");
        }
        let cycles = u64::from(self.dlyr & DLYVLU) * self.adcclk(cx);
        self.delayed = Some(cx.cycle + cycles);
        Ok(())
    }

    /// Software starts the injected group or the regular sequence.
    fn software_start(&mut self, injected: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.is_delayed(injected) {
            return undefined("a software start of the ADC with ADC_DLYR for that group");
        }
        self.start(injected, true, cx.cycle, cx)
    }

    /// Start converting a group at `cycle`, or the next part of it.
    fn start(
        &mut self,
        injected: bool,
        by_software: bool,
        cycle: u64,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.calibration.is_some() {
            return undefined("a start of the ADC's conversions during a calibration");
        }
        let group = if injected { self.injected } else { self.regular };
        if group.running {
            return undefined("a start of the ADC's conversions during those of the same group");
        }
        self.modes_check()?;
        if injected {
            self.injected_check()?;
        } else {
            self.sequence_check()?;
        }
        self.supply_check(cx)?;
        if injected {
            self.injected.running = true;
        } else {
            self.regular.running = true;
        }
        self.endless_check()?;
        if !injected && self.injected.running {
            // Section 9.2.4: "the rule sequence conversion is executed again
            // after the injection sequence conversion is completed".
            self.waiting = by_software;
        } else {
            // A regular conversion under way is reset, and starts again.
            let interrupts = self.job.is_some();
            self.begin(cycle, interrupts, cx);
        }
        Ok(())
    }

    /// Refuse modes that table 9-5 does not have.
    fn modes_check(&self) -> Result<(), PeripheralFault> {
        let set = |bit| self.ctlr1 & bit != 0;
        if set(DISCEN) && set(JDISCEN) {
            return undefined("DISCEN together with JDISCEN in ADC_CTLR1");
        }
        if (set(DISCEN) || set(JDISCEN)) && self.ctlr2 & CONT != 0 {
            return undefined("DISCEN or JDISCEN in ADC_CTLR1 together with CONT in ADC_CTLR2");
        }
        if set(JAUTO) && (set(DISCEN) || set(JDISCEN)) {
            return undefined("JAUTO together with DISCEN or JDISCEN in ADC_CTLR1");
        }
        if set(JAUTO) && !set(SCAN) {
            return undefined("JAUTO without SCAN in ADC_CTLR1");
        }
        if set(JAUTO) && self.ctlr2 & JEXTTRIG != 0 {
            return undefined("JAUTO in ADC_CTLR1 together with JEXTTRIG in ADC_CTLR2");
        }
        Ok(())
    }

    /// Refuse a start of the injected group with settings that no document
    /// gives a meaning.
    fn injected_check(&self) -> Result<(), PeripheralFault> {
        if self.ctlr1 & JAUTO != 0 {
            return undefined("a start of the ADC's injected group with JAUTO in ADC_CTLR1");
        }
        if self.ctlr1 & JDISCEN != 0 && self.ctlr1 & SCAN == 0 && self.isqr & JL != 0 {
            return undefined("JDISCEN with several channels but without SCAN in ADC_CTLR1");
        }
        self.injected_channels_check()
    }

    fn injected_channels_check(&self) -> Result<(), PeripheralFault> {
        (0..self.injected_length())
            .try_for_each(|position| self.channel_check(self.injected_at(position)))
    }

    /// Refuse a start of the regular sequence with settings that no document
    /// gives a meaning.
    fn sequence_check(&self) -> Result<(), PeripheralFault> {
        if self.ctlr1 & JAUTO != 0 {
            self.injected_channels_check()?;
        }
        if self.ctlr1 & DISCEN != 0 && self.ctlr1 & SCAN == 0 && self.rsqr[0] & L != 0 {
            return undefined("DISCEN with several channels but without SCAN in ADC_CTLR1");
        }
        (0..self.length()).try_for_each(|position| self.channel_check(self.listed_at(position)))
    }

    /// Refuse an injected group that repeats while the regular sequence waits.
    fn endless_check(&self) -> Result<(), PeripheralFault> {
        let repeats = self.ctlr2 & CONT != 0 && self.ctlr1 & JAUTO == 0;
        if repeats && self.injected.running && self.regular.running {
            return undefined(
                "the ADC's injected group with CONT in ADC_CTLR2 while the regular sequence waits",
            );
        }
        Ok(())
    }

    /// Refuse a channel that the chip does not have, or that has no voltage.
    fn channel_check(&self, channel: usize) -> Result<(), PeripheralFault> {
        match (channel, (self.ctlr1 & CALVOL) >> 25) {
            (VCAL, 0b00 | 0b11) => {
                undefined("the ADC's channel 9 with an invalid CALVOL in ADC_CTLR1")
            }
            (0..=VCAL, _) => Ok(()),
            _ => refused("a reserved channel of the ADC"),
        }
    }

    /// Check VDD, ADCCLK and tSTAB for a start.
    fn supply_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let vdd = self.vdd(cx)?;
        if vdd < 2.8 {
            return undefined("an ADC conversion with VDD below 2.8 V");
        }
        // DS table 3-23.
        let most = match vdd {
            ..3.2 => 6_000_000,
            ..4.5 => 12_000_000,
            _ => 24_000_000,
        };
        let hz = cx.shared::<Shared>().clocks.hclk() / self.adcclk(cx);
        if !(1_000_000..=most).contains(&hz) {
            let (kind, time) = (FindingKind::ClockFrequency, cx.time());
            let by = "the ADC, whose clock is outside its range";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        if cx.time() < self.on_since + self.wiring.stabilisation {
            hasty("an ADC conversion within tSTAB (7 us) of ADON", cx);
        }
        Ok(())
    }

    /// How many channels the sequence has.
    fn length(&self) -> usize {
        if self.ctlr1 & SCAN == 0 { 1 } else { ((self.rsqr[0] & L) >> 20) as usize + 1 }
    }

    /// The channel at `position` of the sequence, from 0 on.
    fn listed_at(&self, position: usize) -> usize {
        (self.rsqr[2 - position / 6] >> (position % 6 * 5) & 0x1F) as usize
    }

    /// How many channels the injected group has.
    fn injected_length(&self) -> usize {
        if self.ctlr1 & SCAN == 0 { 1 } else { self.injected_listed() }
    }

    /// The number of conversions that JL gives.
    fn injected_listed(&self) -> usize {
        ((self.isqr & JL) >> 20) as usize + 1
    }

    /// The channel at `position` of the injected group, from 0 on. Section
    /// 9.3.12: the last is JSQ4's, so a shorter group starts at a later one.
    fn injected_at(&self, position: usize) -> usize {
        let field = 4 - self.injected_listed() + position;
        (self.isqr >> (5 * field) & 0x1F) as usize
    }

    /// The cycles of ADCCLK for which `channel` is sampled.
    fn sampling(&self, channel: usize) -> u64 {
        SAMPLING[(self.samptr[1 - channel / 10] >> (channel % 10 * 3) & 0b111) as usize]
    }

    // ---- conversions ----

    /// Begin the next conversion at `cycle`, if there is one to do. `switches`
    /// says that it is of another group than the last.
    fn begin(&mut self, cycle: u64, switches: bool, cx: &BusCx) {
        let injected = self.injected.running;
        let channel = if injected {
            if self.injected.position == 0 || self.ctlr1 & JDISCEN != 0 {
                self.statr |= JSTRT;
            }
            self.injected_at(self.injected.position)
        } else if self.regular.running {
            self.statr |= STRT;
            self.waiting = false;
            self.listed_at(self.regular.position)
        } else {
            return;
        };
        let adcclk = self.adcclk(cx);
        let gap = match (switches, adcclk) {
            (false, _) => 0,
            (true, 2) => 2,
            (true, _) => 1,
        };
        let sampled_at = cycle + (gap + self.sampling(channel)) * adcclk;
        self.job = Some(Job {
            injected,
            channel,
            window: (self.wdltr, self.wdhtr),
            adcclk,
            sampled_at,
            done_at: sampled_at + CONVERTING * adcclk,
            code: None,
        });
    }

    /// The cycle of the next step of the conversion under way.
    fn job_due(&self) -> Option<u64> {
        self.job.map(|job| if job.code.is_none() { job.sampled_at } else { job.done_at })
    }

    /// The cycle at which there is something to do next.
    fn due(&self) -> Option<u64> {
        let calibration = self.calibration.map(|(_, end)| end);
        [self.job_due(), self.delayed, calibration].into_iter().flatten().min()
    }

    /// Take the steps that are due by now, in order.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        while let Some(due) = self.due().filter(|&due| due <= cx.cycle) {
            if let Some((bit, _)) = self.calibration.take_if(|&mut (_, end)| end == due) {
                if bit == CAL {
                    // The calibration code, which no document describes.
                    self.rdatar = None;
                }
            } else if self.job_due() == Some(due) {
                self.job_step(cx)?;
            } else {
                self.delayed = None;
                self.start(self.dlyr & DLYSRC != 0, false, due, cx)?;
            }
        }
        Ok(())
    }

    /// Take the next step of the conversion under way. One that faults is over,
    /// or its step stays due for ever.
    fn job_step(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mut job = self.job.take().expect("a step is due");
        if job.adcclk != self.adcclk(cx) {
            return undefined("a change of ADCPRE in RCC_CFGR0 during an ADC conversion");
        }
        let Some(code) = job.code else {
            job.code = Some(self.sample(job.channel, cx)?);
            self.job = Some(job);
            return Ok(());
        };
        let alarmed = self.watch(job, code, cx);
        if job.injected {
            self.injected_done(code);
        } else {
            self.done(code);
        }
        let goes_on = self.injected.running || self.regular.running;
        if alarmed && goes_on && self.ctlr1 & AWDIE != 0 && self.ctlr1 & SCAN != 0 {
            return undefined("the ADC's watchdog during a scan with AWDIE, which aborts the scan");
        }
        self.begin(job.done_at, job.injected != self.injected.running, cx);
        Ok(())
    }

    /// Sample `channel`. The code, if the voltage is known.
    fn sample(&self, channel: usize, cx: &mut BusCx) -> Result<Option<u16>, PeripheralFault> {
        let vdd = self.vdd(cx)?;
        self.channel_check(channel)?;
        let volts = match channel {
            VREF => Some(self.wiring.vrefint),
            // Section 9.3.2: 01 is 2/4 of AVDD, and 10 is 3/4.
            VCAL if (self.ctlr1 & CALVOL) >> 25 == 0b01 => Some(vdd / 2.0),
            VCAL => Some(vdd * 0.75),
            _ => self.outside(channel, cx),
        };
        Ok(volts.map(|volts| code(volts, vdd, BITS)))
    }

    /// The voltage of the pin of `channel`, if it is known.
    fn outside(&self, channel: usize, cx: &mut BusCx) -> Option<f64> {
        let (port, pin) = PINS[channel];
        let net = cx.shared::<Shared>().inputs[&port].pads[pin].net;
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(net, rails.gnd));
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// Set AWD if the watchdog guards the channel of `job` and its result is
    /// outside the window. Table 9-6. Whether it is.
    fn watch(&mut self, job: Job, code: Option<u16>, cx: &mut BusCx) -> bool {
        let enable = if job.injected { JAWDEN } else { AWDEN };
        let guarded = self.ctlr1 & AWDSGL == 0 || self.ctlr1 & AWDCH == job.channel as u32;
        if self.ctlr1 & enable == 0 || !guarded {
            return false;
        }
        let Some(code) = code else {
            let by = "the ADC's watchdog after a conversion of an unknown voltage";
            cx.report(Finding::undefined_register(cx.time(), by));
            return false;
        };
        let (low, high) = job.window;
        let alarmed = !(low..=high).contains(&code.into());
        if alarmed {
            self.statr |= AWD;
        }
        alarmed
    }

    /// An injected conversion ends, with `code` if it is known.
    fn injected_done(&mut self, code: Option<u16>) {
        let position = self.injected.position;
        let offset = self.iofr[position] as i32;
        // Tables 9-1 and 9-2: the sign is above the ten bits.
        let shift = if self.ctlr2 & ALIGN == 0 { 0 } else { 15 - BITS };
        self.idatar[position] = code.map(|code| ((i32::from(code) - offset) << shift) as u16);
        let last = position + 1 == self.injected_length();
        if last {
            self.statr |= JEOC | EOC;
        }
        let repeats = self.ctlr2 & CONT != 0 && self.ctlr1 & JAUTO == 0;
        self.injected.position = if last { 0 } else { position + 1 };
        self.injected.running = self.ctlr1 & JDISCEN == 0 && (!last || repeats);
    }

    /// A conversion of the regular sequence ends, with `code` if it is known.
    fn done(&mut self, code: Option<u16>) {
        let shift = if self.ctlr2 & ALIGN == 0 { 0 } else { 16 - BITS };
        self.rdatar = code.map(|code| code << shift);
        self.requesting = self.ctlr2 & DMA != 0;
        let part = ((self.ctlr1 & DISCNUM) >> 13) as usize + 1;
        self.regular.position += 1;
        let last = self.regular.position == self.length();
        let parted = self.ctlr1 & DISCEN != 0 && self.regular.position.is_multiple_of(part);
        if last {
            self.statr |= EOC;
            self.regular.position = 0;
        }
        self.regular.running = !parted && (!last || self.ctlr2 & CONT != 0);
        if last && self.ctlr1 & JAUTO != 0 {
            self.injected = Group { running: true, position: 0 };
        }
    }

    /// End the conversions and a calibration, and start both groups over.
    fn stop(&mut self) {
        (self.regular, self.injected) = (Group::default(), Group::default());
        self.waiting = false;
        (self.job, self.delayed, self.calibration) = (None, None, None);
    }

    // ---- interrupts and DMA ----

    /// Whether a flag requests the interrupt. Section 9.3.2.
    fn interrupts_now(&self) -> bool {
        let enabled = [(EOCIE, EOC), (JEOCIE, JEOC), (AWDIE, AWD)];
        enabled.into_iter().any(|(enable, flag)| self.ctlr1 & enable != 0 && self.statr & flag != 0)
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if self.interrupts_now() != before && self.changed_at != cycle {
            self.interrupted_before = before;
            self.changed_at = cycle;
        }
        result
    }

    /// Drive the DMA request, if it changed, and tell RCC.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        self.rcc_tell(cx);
        if self.requested != Some(self.requesting) {
            self.requested = Some(self.requesting);
            let drive = if self.requesting { Drive::High } else { Drive::Low };
            cx.drive(self.wiring.request, drive);
        }
    }

    // ---- registers ----

    /// ADC_CTLR2 as it reads.
    fn ctlr2_read(&self) -> u32 {
        let waiting = if self.waiting { SWSTART } else { 0 };
        self.ctlr2 | waiting | self.calibration.map_or(0, |(bit, _)| bit)
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let index = |registers: &[u32]| registers.iter().position(|&at| at == offset);
        if let Some(index) = index(&reg::SAMPTR) {
            return Ok(self.samptr[index]);
        }
        if let Some(index) = index(&reg::RSQR) {
            return Ok(self.rsqr[index]);
        }
        if let Some(index) = index(&reg::IOFR) {
            return Ok(self.iofr[index]);
        }
        if let Some(index) = index(&reg::IDATAR) {
            return Ok(defined(self.idatar[index], cx));
        }
        Ok(match offset {
            reg::STATR => self.statr,
            reg::CTLR1 => self.ctlr1,
            reg::CTLR2 => self.ctlr2_read(),
            reg::WDHTR => self.wdhtr,
            reg::WDLTR => self.wdltr,
            reg::ISQR => self.isqr,
            reg::RDATAR => {
                self.statr &= !EOC;
                self.requesting = false;
                defined(self.rdatar, cx)
            }
            reg::DLYR => self.dlyr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn ctlr1_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        bits_check(value, CTLR1_BITS)?;
        if value & (AWDEN | JAWDEN) != 0 && value & AWDSGL != 0 && (value & AWDCH) as usize > VCAL {
            return refused("a reserved channel of the ADC's watchdog (ADC_CTLR1 AWDCH)");
        }
        let changed = self.ctlr1 ^ value;
        if self.job.is_some() && changed & CTLR1_FIXED != 0 {
            return undefined(IN_CONVERSION);
        }
        if changed & (SCAN | DISCEN | DISCNUM) != 0 {
            self.regular.position = 0;
        }
        if changed & (SCAN | JDISCEN | JAUTO) != 0 {
            self.injected.position = 0;
        }
        self.ctlr1 = value;
        Ok(())
    }

    fn ctlr2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        bits_check(value, CTLR2_BITS)?;
        regular_trigger(value)?;
        injected_trigger(value)?;
        let repeated = value == self.ctlr2_read();
        let new = value & !COMMANDS;
        let changed = self.ctlr2 ^ new;
        if new & ADON == 0 {
            if value & COMMANDS != 0 {
                return undefined("a start or a calibration in ADC_CTLR2 with ADON clear");
            }
            self.stop();
        } else if changed & ADON != 0 {
            if value & COMMANDS != 0 {
                return undefined("a start or a calibration in the write that sets ADON");
            }
            self.on_since = cx.time();
        } else if self.job.is_some() && changed & ALIGN != 0 {
            return undefined(IN_CONVERSION);
        }
        self.ctlr2 = new;
        self.timers_tell(cx);
        self.endless_check()?;
        self.requesting &= new & DMA != 0;
        self.calibration_write(value & (CAL | RSTCAL), cx)?;
        let started = match value & (SWSTART | JSWSTART) {
            // A write that keeps a waiting SWSTART starts nothing more.
            SWSTART if self.waiting => 0,
            started => started,
        };
        if started == SWSTART | JSWSTART {
            return undefined("SWSTART together with JSWSTART in ADC_CTLR2");
        }
        if started == SWSTART && new & EXTSEL != EXTSEL
            || started == JSWSTART && new & JEXTSEL != JEXTSEL
        {
            return undefined("a software start with another trigger selected in ADC_CTLR2");
        }
        if started != 0 {
            return self.software_start(started == JSWSTART, cx);
        }
        // Section 9.3.3: "when this bit is 1, writing 1 will start the
        // conversion", if nothing else changes.
        if repeated && new & ADON != 0 { self.software_start(false, cx) } else { Ok(()) }
    }

    /// Take RSTCAL and CAL of a write with ADON set.
    fn calibration_write(&mut self, bits: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match self.calibration {
            Some((bit, _)) if bits == bit => return Ok(()),
            Some(_) if self.ctlr2 & ADON != 0 => {
                return undefined(
                    "a change of RSTCAL or CAL in ADC_CTLR2 before hardware clears it",
                );
            }
            _ => {}
        }
        let cycles = match bits {
            0 => return Ok(()),
            RSTCAL => RESETTING,
            CAL => CALIBRATING,
            _ => return undefined("RSTCAL together with CAL in ADC_CTLR2"),
        };
        if self.job.is_some() || self.delayed.is_some() {
            return undefined("a calibration of the ADC during a conversion");
        }
        let adcclk = self.adcclk(cx);
        // Section 9.2.2: "the power-up state (ADON=1) for more than at least
        // two ADC clock cycles".
        let hclk = cx.shared::<Shared>().clocks.hclk();
        if bits == CAL
            && cx.time() < self.on_since + Time::from_ps(2 * adcclk * 1_000_000_000_000 / hclk)
        {
            hasty("a calibration of the ADC within two cycles of its clock of ADON", cx);
        }
        self.calibration = Some((bits, cx.cycle + cycles * adcclk));
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let index = |registers: &[u32]| registers.iter().position(|&at| at == offset);
        if let Some(index) = index(&reg::RSQR) {
            bits_check(value, if index == 0 { L | 0xF_FFFF } else { 0x3FFF_FFFF })?;
            self.sequence_change_check()?;
            self.rsqr[index] = value;
            self.regular.position = 0;
            return Ok(());
        }
        if let Some(index) = index(&reg::SAMPTR) {
            return self.samptr_write(index, value);
        }
        if let Some(index) = index(&reg::IOFR) {
            bits_check(value, TEN_BITS)?;
            self.iofr[index] = value;
            return Ok(());
        }
        match offset {
            // Writing 1 does nothing.
            reg::STATR => self.statr &= value,
            reg::CTLR1 => self.ctlr1_write(value)?,
            reg::CTLR2 => self.ctlr2_write(value, cx)?,
            reg::WDHTR => {
                bits_check(value, TEN_BITS)?;
                self.wdhtr = value;
            }
            reg::WDLTR => {
                bits_check(value, TEN_BITS)?;
                self.wdltr = value;
            }
            reg::ISQR => {
                bits_check(value, JL | 0xF_FFFF)?;
                self.sequence_change_check()?;
                self.isqr = value;
                self.injected.position = 0;
            }
            // ADC_RDATAR and ADC_IDATARx are read-only.
            offset if offset == reg::RDATAR || reg::IDATAR.contains(&offset) => {}
            reg::DLYR => {
                bits_check(value, DLYSRC | DLYVLU)?;
                if self.delayed.is_some() && value != self.dlyr {
                    return undefined("a change of ADC_DLYR while it delays a trigger");
                }
                self.dlyr = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Refuse a change of the sequences during a conversion.
    fn sequence_change_check(&self) -> Result<(), PeripheralFault> {
        if self.job.is_some() {
            return undefined("a write to ADC_RSQRx or ADC_ISQR during a conversion");
        }
        Ok(())
    }

    fn samptr_write(&mut self, index: usize, value: u32) -> Result<(), PeripheralFault> {
        bits_check(value, [0x3_FFFF, 0x3FFF_FFFF][index])?;
        let sampling = self.job.filter(|job| job.code.is_none()).map(|job| job.channel);
        let before = sampling.map(|channel| self.sampling(channel));
        self.samptr[index] = value;
        if sampling.map(|channel| self.sampling(channel)) != before {
            return undefined("a change of the sampling time of the channel that the ADC samples");
        }
        Ok(())
    }

    /// The offset of the register that an access is to.
    fn access_check(
        &self,
        addr: u32,
        is_whole: bool,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the ADC with its clock disabled in RCC_APB2PCENR");
        }
        if !is_whole {
            return refused("a byte or half-word access to an ADC register");
        }
        Ok(addr - self.base)
    }
}

/// What EXTSEL selects in `ctlr2`, ADC_CTLR2, if EXTTRIG enables the trigger.
/// Table 9-3.
fn regular_trigger(ctlr2: u32) -> Result<Option<Start>, PeripheralFault> {
    if ctlr2 & EXTTRIG == 0 {
        return Ok(None);
    }
    Ok(match (ctlr2 & EXTSEL) >> 17 {
        0b000 => Some(Start::Trgo(0)),
        0b001 => Some(Start::Channel(0, 1)),
        0b010 => Some(Start::Channel(0, 2)),
        0b011 => Some(Start::Trgo(1)),
        0b100 => Some(Start::Channel(1, 1)),
        0b101 => Some(Start::Channel(1, 2)),
        0b110 => Some(Start::Pin(0)),
        // SWSTART.
        _ => None,
    })
}

/// What JEXTSEL selects in `ctlr2`, ADC_CTLR2, if JEXTTRIG enables the trigger.
/// Table 9-4.
fn injected_trigger(ctlr2: u32) -> Result<Option<Start>, PeripheralFault> {
    if ctlr2 & JEXTTRIG == 0 {
        return Ok(None);
    }
    Ok(match (ctlr2 & JEXTSEL) >> 12 {
        0b000 => Some(Start::Channel(0, 3)),
        0b001 => Some(Start::Channel(0, 4)),
        0b010 => Some(Start::Channel(1, 3)),
        0b011 => Some(Start::Channel(1, 4)),
        0b110 => Some(Start::Pin(1)),
        // JSWSTART.
        0b111 => None,
        _ => return refused("a reserved trigger of the ADC (ADC_CTLR2 JEXTSEL)"),
    })
}

/// Refuse a `value` with bits that are not in `bits`.
fn bits_check(value: u32, bits: u32) -> Result<(), PeripheralFault> {
    if value & !bits != 0 { refused("a reserved bit of an ADC register") } else { Ok(()) }
}

const IN_CONVERSION: &str = "a change of the ADC's settings during a conversion";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        // The DMA reads a result as a half-word.
        let at = addr - self.base;
        let is_result = at == reg::RDATAR || reg::IDATAR.contains(&at);
        let is_whole = size == Size::Word || size == Size::Half && is_result;
        let offset = self.access_check(addr, is_whole, cx)?;
        let result = self.noting(cx.cycle, |regs| regs.register_read(offset, cx));
        self.outputs_drive(cx);
        result
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.access_check(addr, size == Size::Word, cx)?;
        let result = self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx));
        self.outputs_drive(cx);
        result
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    /// Standby mode stops the ADC's clock (reference manual V1.9 section
    /// 2.3.3), and no document says what becomes of a conversion.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.due().is_some() {
            return undefined("Standby mode while the ADC converts or calibrates");
        }
        if mode.is_some() && self.triggers().iter().any(|on| matches!(on, Some(Start::Pin(_)))) {
            return refused("Standby mode with the ADC on, which a pin triggers");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.stop();
        self.requesting = false;
        self.outputs_drive(cx);
        self.clone_from(initial);
        self.timers_tell(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
