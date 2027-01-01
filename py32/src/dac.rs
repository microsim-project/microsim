//! DAC, the digital-to-analogue converter of the PY32F07x: PY32F07X Reference
//! Manual V0.2 ("RM") chapter 15, and PY32F072 Datasheet V1.3 ("DS") table
//! 5-26, which is table 5-26 of the PY32F071 Datasheet V0.8 too. RM V0.7, in
//! Chinese, says the same but for DACCENx.
//!
//! Each of the two channels has its data in DHR, whichever register it was
//! written to, and converts DOR. DHR goes to DOR (section 15.3.4):
//!
//! - one PCLK cycle after a write of it, without a trigger
//! - one after SWTRIGx
//! - three after a rising edge of TRGO of TIM2, TIM3, TIM6, TIM7 or TIM15
//!
//! With WAVEx, each trigger adds noise or a triangle wave to it (sections
//! 15.3.8 and 15.3.9), whose first step is that of figures 15-6 and 15-9. A sum
//! of the noise stops at 4095. A change of DHR, of WAVEx, or TENx clear starts
//! either again.
//!
//! The converter takes DOR in with DAC_CLK, one or two cycles later (section
//! 15.3.11), and only with ENx. DOR may be loaded with ENx clear, and without a
//! trigger only a change of it has a DAC_CLK. What the output is when ENx is
//! set with another value in DOR than the converter last took in is not said,
//! so it is unknown until the next DAC_CLK.
//!
//! The output is VCC × DOR / 4096. No chip has a pin for VREF+. It is within
//! 0.2 V of either supply, or with BOFFx from 0.5 mV to VCC - 10 mV. With
//! DACCENx it is the signal `<name>1_VIN` or `<name>2_VIN`, for the ADC and the
//! comparators, and otherwise it is on PA4 or PA5, whatever the mode of their
//! GPIO. BOFFx puts 15 kΩ in series, the most that DS gives. An output with its
//! buffer that carries more than into the least load, 5 kΩ, is a finding.
//!
//! tSETTLING is for a step of the whole range, and the output takes a part of
//! it for a smaller one. It goes to its new voltage at once when that time is
//! over, or where the next step comes first, as far as it got. For the 10 µs
//! that a channel may take to wake up, tWAKEUP, its output is unknown.
//!
//! With DMAENx, a trigger by a timer requests an item on the signal
//! `<name>1_DMA` or `<name>2_DMA` as it loads DOR. If the last request is not
//! served by then it makes none, and sets DMAUDRx.
//!
//! A finding:
//!
//! - triggers of a channel less than 1 µs apart (section 15.3.6)
//! - DHR changed while WAVEx makes a wave, where AN1033E V1.7 section 7 says
//!   that "DHR will maintain the value from the previous cycle"
//!
//! The PY32F071-E's and PY32F072-E's ([`f07x_e_add`]) is that but for this, by
//! the PY32F07X-E Reference Manual V0.2 chapter 15. Table 5-28 of either
//! datasheet has the same values.
//!
//! - The output is VCCA × DOR / 4095 (section 15.3.5).
//! - AN1033E is not about it, so a change of DHR during a wave is no finding.
//!
//! The PY32L090's ([`l090_add`]) has one channel, on PC6, by the PY32L090
//! Reference Manual (Chinese) V0.2 chapter 13 and the PY32L090 Datasheet V1.4
//! tables 5-39 and 5-40:
//!
//! - DAC_CR1 is the lower half of DAC_CR. SWTRIG is in DAC_CR2, with VREFSEL,
//!   which puts VREFBUF in the place of VREFP, or of VCC on a package without a
//!   pin for that. VREFBUF has to be at 2.5 V then, and VCC at 2.8 V or more.
//! - The output is on PC6, or without its buffer and with INTEREN inside the
//!   chip. With DACCEN it is on both, for the ADC to calibrate it.
//! - A triangle wave turns as it gets to 4095 (section 13.3.11).
//! - A change of DHR during a wave is no finding. Puya's application note
//!   AN1112 does not have it.
//! - The model's DAC has no offset. The trimming of one, in DAC_CALR, and
//!   BUF_CAL, the calibration by the buffer, are a fault.
//!
//! Not modelled, and a fault:
//!
//! - EXTI line 9 as a trigger. RM does not say whether it needs the line's
//!   event or interrupt unmasked.
//! - a triangle wave above 4095, but for DHR at 4095. Section 15.3.9 discards
//!   the overflow, and says in a note that the output stays at its maximum.
//! - SWTRIGx without TENx and TSELx that select it
//! - TSELx or MAMPx changed while ENx is set, which sections 15.3.6 and 15.3.9
//!   rule out
//! - a channel that is on with VCC below 2.2 V
//! - stopping the clock of the DAC with a channel on or with a trigger
//! - Stop mode with a channel on, which RM table 6-2 does not have it work in
// TODO: check on hardware: the output with ENx set after DOR was loaded, what
// the registers for DHR read after a write of another of them (the model: DHR,
// in the form of each), whether VREFBUF as the ADC's reference is the DAC's too
// (the model: no), and what AN1033E means by DHR keeping its value. On the
// PY32F071-E and the PY32F072-E whether DACCENx is there: section 15.4.1 of
// their manual reserves the bits, and Puya's header and SVD have them, as
// sections 16.3.5 and 18.4.5 need (the model: yes). And whether the full scale
// is 4095 there and 4096 here.

use std::iter;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Cursor, Drive, DriverId, Electrical, InputId, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_stm32::dac::{MOST, Motion, Wave};
use microsim_stm32::dmamux::acknowledge_of;
use microsim_stm32::gate::{self, Gate, Hold};
use microsim_stm32::timer::trigger_output_of;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::opa::output_of;
use crate::{limits, vrefbuf};

/// Offsets of the registers.
pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SWTRIGR: u32 = 0x04;
    /// DAC_DHR12Rx, DAC_DHR12Lx and DAC_DHR8Rx of each channel.
    pub const DHR: [[u32; 3]; 2] = [[0x08, 0x0C, 0x10], [0x14, 0x18, 0x1C]];
    /// DAC_DHR12RD, DAC_DHR12LD and DAC_DHR8RD, for both channels.
    pub const DHRD: [u32; 3] = [0x20, 0x24, 0x28];
    pub const DOR: [u32; 2] = [0x2C, 0x30];
    pub const SR: u32 = 0x34;

    // The PY32L090's, which has DAC_SWTRIGR's in DAC_CR2.
    pub const CR2: u32 = 0x04;
    pub const CALR: u32 = 0x38;
}

// DAC_CR (section 15.4.1), for channel 1. Those of channel 2 are 16 bits up.
pub const EN: u32 = 1 << 0;
/// The output buffer is off.
pub const BOFF: u32 = 1 << 1;
pub const TEN: u32 = 1 << 2;
pub const TSEL: u32 = 0b111 << 3;
pub const WAVE: u32 = 0b11 << 6;
pub const MAMP: u32 = 0b1111 << 8;
pub const DMAEN: u32 = 1 << 12;
pub const DMAUDRIE: u32 = 1 << 13;
/// The output is on the signal inside the chip.
pub const DACCEN: u32 = 1 << 14;
/// The calibration by the output buffer, on the PY32L090 only.
pub const BUF_CAL: u32 = 1 << 15;
/// Those of either channel.
const CR_BITS: u32 = 0x7FFF;

/// TSEL for EXTI line 9, and for SWTRIG.
const EXTI_9: u32 = 0b110 << 3;
pub const SOFTWARE: u32 = 0b111 << 3;
/// The timers whose TRGO the other values of TSEL select: table 15-2.
const TIMERS: [&str; 5] = ["TIM6", "TIM3", "TIM7", "TIM15", "TIM2"];

/// WAVE for noise. 1x is a triangle wave.
pub const NOISE: u32 = 0b01 << 6;

/// DMAUDR1 in DAC_SR. DMAUDR2 is 16 bits up.
pub const DMAUDR: u32 = 1 << 13;

// DAC_CR2 of the PY32L090: section 13.4.2 of its manual.
pub const SWTRIG: u32 = 1 << 0;
pub const VREFSEL: u32 = 1 << 1;
pub const INTEREN: u32 = 1 << 2;

/// The registers, with the reset values of section 15.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "SWTRIGR", offset: reg::SWTRIGR, reset: Some(0) },
    ModelledRegister { name: "DHR12R1", offset: reg::DHR[0][0], reset: Some(0) },
    ModelledRegister { name: "DHR12L1", offset: reg::DHR[0][1], reset: Some(0) },
    ModelledRegister { name: "DHR8R1", offset: reg::DHR[0][2], reset: Some(0) },
    ModelledRegister { name: "DHR12R2", offset: reg::DHR[1][0], reset: Some(0) },
    ModelledRegister { name: "DHR12L2", offset: reg::DHR[1][1], reset: Some(0) },
    ModelledRegister { name: "DHR8R2", offset: reg::DHR[1][2], reset: Some(0) },
    ModelledRegister { name: "DHR12RD", offset: reg::DHRD[0], reset: Some(0) },
    ModelledRegister { name: "DHR12LD", offset: reg::DHRD[1], reset: Some(0) },
    ModelledRegister { name: "DHR8RD", offset: reg::DHRD[2], reset: Some(0) },
    ModelledRegister { name: "DOR1", offset: reg::DOR[0], reset: Some(0) },
    ModelledRegister { name: "DOR2", offset: reg::DOR[1], reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
];

/// Those of the PY32L090, with the reset values of section 13.4 of its manual.
pub const L090_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "DHR12R", offset: reg::DHR[0][0], reset: Some(0) },
    ModelledRegister { name: "DHR12L", offset: reg::DHR[0][1], reset: Some(0) },
    ModelledRegister { name: "DHR8R", offset: reg::DHR[0][2], reset: Some(0) },
    ModelledRegister { name: "DOR", offset: reg::DOR[0], reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "CALR", offset: reg::CALR, reset: Some(0) },
];

/// DAC_OUT1 and DAC_OUT2: DS table 3-1.
const PINS: &[&str] = &["PA4", "PA5"];
/// DAC_OUT of the PY32L090: its datasheet's table 3-1.
const L090_PINS: &[&str] = &["PC6"];

/// The PCLK cycles from a write of DHR, from SWTRIG and from TRGO to DOR
/// (section 15.3.4), and from then to DAC_CLK (section 15.3.11).
const AFTER_WRITE: [u64; 2] = [1, 1];
const AFTER_SWTRIG: [u64; 2] = [1, 2];
const AFTER_TRGO: [u64; 2] = [3, 2];

const LEAST_VCC: f64 = 2.2;
/// The same with VREFBUF as the reference, and VREFBUF_OUT_SEL for 2.5 V, which
/// it has to be at: PY32L090 Datasheet V1.4 table 5-40 and section 2.12.
const LEAST_VCC_ON_VREFBUF: f64 = 2.8;
const VREFBUF_SELECT: usize = 3;
/// How near the output gets to GND and to VCC, in microvolts, with its buffer
/// and without.
const BUFFERED: [i64; 2] = [200_000, 200_000];
const UNBUFFERED: [i64; 2] = [500, 10_000];
/// The least time between triggers.
const TRIGGER_PERIOD: Time = Time::from_us(1);

/// The output on its pin, with the buffer. DS does not give its resistance. The
/// most current is that of 5.3 V, the highest output, at 5 kΩ.
const BUFFER: Electrical = Electrical {
    low: 1.0,
    high: 1.0,
    max_sink: 0.001_06,
    max_source: 0.001_06,
    ..Electrical::PLACEHOLDER
};
/// The same without: RO.
const LADDER: Electrical = Electrical { low: 15_000.0, high: 15_000.0, ..Electrical::PLACEHOLDER };

/// What the DACs of the chips differ in.
struct Traits {
    /// The DOR whose output would be VCC.
    full_scale: f64,
    /// AN1033E is about the chip.
    has_an1033: bool,
    /// The pin of each channel.
    pins: &'static [&'static str],
    /// It is the PY32L090's.
    is_l090: bool,
}

const F07X: Traits = Traits { full_scale: 4096.0, has_an1033: true, pins: PINS, is_l090: false };
const F07X_E: Traits = Traits { full_scale: 4095.0, has_an1033: false, ..F07X };
const L090: Traits = Traits { has_an1033: false, pins: L090_PINS, is_l090: true, ..F07X };

/// Add the DAC, with its outputs inside the chip, the signals of
/// [`output_of`], and its DMA requests.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F07X, description, chip, cx);
}

/// Add that of the PY32F071-E or the PY32F072-E.
pub fn f07x_e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F07X_E, description, chip, cx);
}

/// Add that of the PY32L090.
pub fn l090_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&L090, description, chip, cx);
}

fn add_with(
    traits: &'static Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the DAC has one interrupt") };
    let rails = cx.sim.rails(cx.sim.component()).expect("the chip has rails");
    let outputs = (0..traits.pins.len()).map(|which| {
        let pin = cx.pin(traits.pins[which]);
        let inside = cx.signal(&output_of(name, which));
        let signal = match traits.pins {
            [_] => format!("{name}_DMA"),
            _ => format!("{name}{}_DMA", which + 1),
        };
        let request = cx.signal(&signal);
        Output {
            drivers: [
                cx.sim.driver_add(pin, BUFFER),
                cx.sim.driver_add(pin, LADDER),
                cx.sim.driver_add(inside, Electrical::PLACEHOLDER),
            ],
            request: cx.sim.driver_add(request, Electrical::PLACEHOLDER),
            acknowledge: cx.signal(&acknowledge_of(&signal)),
        }
    });
    let outputs = outputs.collect();
    let vrefbuf = traits.is_l090.then(|| Vrefbuf {
        nets: vrefbuf::SIGNALS.map(|signal| cx.signal(signal)),
        volts: cx.voltages[vrefbuf::L090_VOLTAGES[VREFBUF_SELECT]].as_volts(),
        start_up: limits::longest(chip, "tstart_VREFBUF"),
    });
    let reference = if traits.is_l090 { cx.reference(chip) } else { None };
    let mut crossing =
        || cx.sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, 1.0, Time::ZERO);
    let supply = [crossing(), crossing()];
    let wiring = Wiring {
        outputs,
        triggers: TIMERS.map(|timer| cx.signal(&trigger_output_of(timer))),
        rails,
        reference: reference.unwrap_or(rails.vcc),
        vrefbuf,
        supply,
        settling: cx.time("tSETTLING"),
        wake_up: limits::longest(chip, if traits.is_l090 { "tWAKEUP(DAC)" } else { "tWAKEUP" }),
    };
    let regs = Regs {
        traits,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wiring: Arc::new(wiring),
        cr: 0,
        cr2: 0,
        vrefbuf: None,
        sr: 0,
        channels: [Channel::default(), Channel::default()],
        watched: None,
        interrupted_before: false,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// What the DAC is connected to.
struct Wiring {
    outputs: Vec<Output>,
    /// TRGO of [`TIMERS`].
    triggers: [NetId; 5],
    rails: Rails,
    /// VREFP, which is VCC where the package has no pin for it.
    reference: NetId,
    /// The other reference, if the chip has it for the DAC.
    vrefbuf: Option<Vrefbuf>,
    /// Two that see the reference move.
    supply: [InputId; 2],
    /// This chip's tSETTLING, and the longest tWAKEUP.
    settling: Time,
    wake_up: Time,
}

/// VREFBUF as the DAC sees it.
struct Vrefbuf {
    /// [`vrefbuf::SIGNALS`].
    nets: [NetId; 4],
    /// This chip's 2.5 V.
    volts: f64,
    /// The longest that it takes to start.
    start_up: Time,
}

/// What a channel is connected to.
struct Output {
    /// The pin with the buffer and without, and the signal inside the chip.
    drivers: [DriverId; 3],
    /// The DMA request, and the signal that acknowledges it by each change.
    request: DriverId,
    acknowledge: NetId,
}

/// Load and convert, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    let (always, supplies) = cx.regs(|regs| {
        let wiring = &regs.wiring;
        let acknowledges = wiring.outputs.iter().map(|output| output.acknowledge);
        let vrefbuf = wiring.vrefbuf.iter().flat_map(|vrefbuf| vrefbuf.nets);
        let always: Vec<NetId> = acknowledges.chain(vrefbuf).collect();
        (always, [wiring.rails.vcc, wiring.reference])
    });
    loop {
        let wake = cx.access(|regs, bus| {
            regs.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let (is_on, triggers) =
            cx.regs(|regs| (regs.is_on(), [0, 1].map(|which| regs.trigger(which))));
        let supplies = supplies.into_iter().filter(|_| is_on);
        let nets = triggers.into_iter().flatten().chain(always.iter().copied()).chain(supplies);
        first(
            [cx.written(), cx.clock_changed()]
                .into_iter()
                .chain(wake.map(|cycle| cx.until(cycle)))
                .chain(nets.map(|net| cx.changed(net))),
        )
        .await;
    }
}

/// What a channel does at a cycle to come.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Step {
    /// DHR goes to DOR, and DAC_CLK rises this many PCLK cycles later.
    Load { clock: u64, by: Source },
    /// DAC_CLK rises.
    Clock,
}

/// The voltage of a reference, or when it will have one.
enum Reference {
    At(f64),
    From(Time),
}

/// What loads DOR.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Source {
    Write,
    Software,
    Timer,
}

/// A channel, but for its bits in DAC_CR and DAC_SR.
#[derive(Clone, Default)]
struct Channel {
    dhr: u16,
    dor: u16,
    /// SWTRIGx.
    software: bool,
    /// What is to come, by cycle.
    steps: Vec<(u64, Step)>,
    wave: Wave,
    /// How far TRGO was followed.
    seen: Option<Cursor>,
    triggered: Option<Time>,
    /// While it is on, when its output is known: once it is awake.
    ready: Option<Time>,
    /// What the converter took in last.
    converted: u16,
    /// DOR had another value than that when ENx was set, and no DAC_CLK came
    /// since.
    stale: bool,
    /// The output, once it is awake.
    motion: Option<Motion>,
    /// What [`Output::drivers`] were last driven to.
    driven: [Option<Drive>; 3],
    /// The DMA request, its level as last driven, and how far the acknowledges
    /// were followed.
    requesting: bool,
    requested: Option<bool>,
    acknowledged: Option<Cursor>,
}

impl Channel {
    /// The value for DOR after a trigger with `cr`, the bits of DAC_CR as
    /// channel 1 has them, and the wave's next step. A triangle wave `turns` at
    /// 4095.
    fn next(&mut self, cr: u32, turns: bool) -> Result<u16, PeripheralFault> {
        let amplitude = Wave::amplitude((cr & MAMP) >> 8);
        match cr & WAVE {
            0 => Ok(self.dhr),
            // Figure 15-5.
            NOISE => Ok((self.dhr + self.wave.noise(amplitude)).min(MOST)),
            _ if turns && self.dhr == MOST => Ok(MOST),
            _ if turns => Ok(self.dhr + self.wave.triangle(amplitude.min(MOST - self.dhr))),
            _ => match self.dhr + self.wave.triangle(amplitude) {
                sum @ ..=MOST => Ok(sum),
                _ if self.dhr == MOST => Ok(MOST),
                _ => undefined("a triangle wave of the DAC above 4095"),
            },
        }
    }

    /// The output of a converter with `cr` and a reference of `volts`, in
    /// microvolts, if that would be the reference at `full_scale`.
    fn target(&self, cr: u32, volts: f64, full_scale: f64) -> i64 {
        let [low, high] = if cr & BOFF == 0 { BUFFERED } else { UNBUFFERED };
        let output = microvolts(volts * f64::from(self.converted) / full_scale);
        output.clamp(low, microvolts(volts) - high)
    }
}

/// The registers, and the channels behind them.
#[derive(Clone)]
pub struct Regs {
    traits: &'static Traits,
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Arc<Wiring>,
    cr: u32,
    /// VREFSEL and INTEREN of DAC_CR2.
    cr2: u32,
    /// VREFBUF_OUT_SEL, and since when VREFBUF has been on with it.
    vrefbuf: Option<(usize, Time)>,
    sr: u32,
    channels: [Channel; 2],
    /// The reference that the crossings watch, in microvolts.
    watched: Option<i64>,
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn microvolts(volts: f64) -> i64 {
    (volts * 1e6).round() as i64
}

/// Both channels' values of 16 bits.
fn both([first, second]: [u32; 2]) -> u32 {
    first | second << 16
}

/// DHR as DAC_DHR12Rx, DAC_DHR12Lx and DAC_DHR8Rx have it.
fn aligned(dhr: u16, form: usize) -> u32 {
    let dhr = u32::from(dhr);
    [dhr, dhr << 4, dhr >> 4][form]
}

/// The opposite, for a `value` without other bits.
fn unaligned(value: u32, form: usize) -> Result<u16, PeripheralFault> {
    let (bits, dhr) = [(0xFFF, value), (0xFFF0, value >> 4), (0xFF, value << 4)][form];
    if value & !bits != 0 {
        return refused(RESERVED);
    }
    Ok(dhr as u16)
}

const RESERVED: &str = "a reserved bit of a DAC register";

impl Regs {
    /// The bits of DAC_CR of channel `which`, as channel 1 has them.
    fn cr(&self, which: usize) -> u32 {
        self.cr >> (16 * which) & CR_BITS
    }

    fn is_on(&self) -> bool {
        self.channels.iter().any(|channel| channel.ready.is_some())
    }

    /// The channels that the chip has.
    fn all(&self) -> std::ops::Range<usize> {
        0..self.traits.pins.len()
    }

    /// The TRGO that triggers channel `which`, if one does.
    fn trigger(&self, which: usize) -> Option<NetId> {
        let cr = self.cr(which);
        let select = ((cr & TSEL) >> 3) as usize;
        (cr & TEN != 0).then(|| self.wiring.triggers.get(select).copied()).flatten()
    }

    /// Do what is due by the cycle being processed. The next cycle at which
    /// something is.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        if let Some(Vrefbuf { nets, .. }) = self.wiring.vrefbuf {
            let select = vrefbuf::select_of(nets, cx);
            if select != self.vrefbuf.map(|(select, _)| select) {
                self.vrefbuf = select.map(|select| (select, cx.time()));
            }
        }
        let result =
            self.noting(cx.cycle, |regs| regs.all().try_for_each(|which| regs.follow(which, cx)));
        self.supply_watch(cx);
        let mut wake = None;
        for which in self.all() {
            wake = wake.into_iter().chain(self.convert(which, cx)?).min();
            let steps = self.channels[which].steps.iter().map(|&(cycle, _)| cycle);
            wake = wake.into_iter().chain(steps).min();
        }
        result.map(|()| wake)
    }

    /// Follow what triggers channel `which` and what serves its DMA request,
    /// and load DOR.
    fn follow(&mut self, which: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let wiring = Arc::clone(&self.wiring);
        let trigger = self.trigger(which);
        let channel = &mut self.channels[which];
        let net = wiring.outputs[which].acknowledge;
        let seen = channel.acknowledged.get_or_insert(Cursor::START);
        if cx.nets.changes_since(net, seen, cx.time()).next().is_some() {
            channel.requesting = false;
        }
        if let (Some(net), Some(seen)) = (trigger, &mut channel.seen) {
            let changes = cx.nets.changes_since(net, seen, cx.time());
            let edges: Vec<Time> = changes
                .filter(|change| change.to == Level::High)
                .map(|change| change.time)
                .collect();
            for edge in edges {
                self.start(which, edge, AFTER_TRGO, Source::Timer, cx);
            }
        }
        while let Some(step) = self.step_take(which, cx.cycle) {
            self.do_step(which, step, cx.time())?;
        }
        let channel = &mut self.channels[which];
        if channel.requested != Some(channel.requesting) {
            channel.requested = Some(channel.requesting);
            let level = if channel.requesting { Drive::High } else { Drive::Low };
            cx.drive(wiring.outputs[which].request, level);
        }
        Ok(())
    }

    /// Have DOR loaded after a trigger at `time`, or a write of DHR.
    fn start(
        &mut self,
        which: usize,
        time: Time,
        [load, clock]: [u64; 2],
        by: Source,
        cx: &mut BusCx,
    ) {
        let channel = &mut self.channels[which];
        if by != Source::Write
            && let Some(last) = channel.triggered.replace(time)
            && time - last < TRIGGER_PERIOD
        {
            let (kind, by) = (FindingKind::ClockFrequency, "the DAC, triggered within 1 us");
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        let pclk = cx.shared::<Shared>().clocks.apb_divider();
        let cycle = cx.clock.edge_at_or_after(time) + load * pclk;
        self.channels[which].steps.push((cycle, Step::Load { clock: clock * pclk, by }));
    }

    /// The first step of channel `which` that is due by `cycle`.
    fn step_take(&mut self, which: usize, cycle: u64) -> Option<(u64, Step)> {
        let steps = &mut self.channels[which].steps;
        let (index, _) = steps.iter().enumerate().min_by_key(|(_, (due, _))| *due)?;
        (steps[index].0 <= cycle).then(|| steps.remove(index))
    }

    fn do_step(
        &mut self,
        which: usize,
        (cycle, step): (u64, Step),
        now: Time,
    ) -> Result<(), PeripheralFault> {
        let (cr, settling) = (self.cr(which), self.wiring.settling);
        let turns = self.traits.is_l090;
        let channel = &mut self.channels[which];
        match step {
            Step::Load { clock, by } => {
                let before = channel.dor;
                channel.dor =
                    if by == Source::Write { channel.dhr } else { channel.next(cr, turns)? };
                if by != Source::Write || channel.dor != before {
                    channel.steps.push((cycle + clock, Step::Clock));
                }
                if by == Source::Software {
                    channel.software = false;
                }
                if by == Source::Timer && cr & DMAEN != 0 {
                    if channel.requesting {
                        self.sr |= DMAUDR << (16 * which);
                    }
                    channel.requesting = true;
                }
            }
            Step::Clock => {
                if let Some(ready) = &mut channel.ready {
                    channel.converted = channel.dor;
                    if std::mem::take(&mut channel.stale) {
                        *ready = (*ready).max(now + settling);
                    }
                }
            }
        }
        Ok(())
    }

    /// Move the output of channel `which`. The next cycle at which it moves by
    /// itself.
    fn convert(&mut self, which: usize, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let (now, cr) = (cx.time(), self.cr(which));
        let Some(ready) = self.channels[which].ready else {
            self.drive(which, Drive::HighZ, cx);
            return Ok(None);
        };
        if now < ready {
            self.drive(which, Drive::Unknown, cx);
            return Ok(Some(cx.clock.edge_at_or_after(ready)));
        }
        let volts = match self.reference(cx)? {
            Reference::At(volts) => volts,
            Reference::From(time) => {
                self.drive(which, Drive::Unknown, cx);
                return Ok(Some(cx.clock.edge_at_or_after(time)));
            }
        };
        let channel = &mut self.channels[which];
        if channel.stale {
            channel.motion = None;
            self.drive(which, Drive::Unknown, cx);
            return Ok(None);
        }
        let to = channel.target(cr, volts, self.traits.full_scale);
        let motion = channel.motion.get_or_insert(Motion::resting(to, now));
        if motion.to != to {
            *motion = motion.onwards(to, volts * 1e6, self.wiring.settling, now);
        }
        let (output, end) = (motion.output(now), motion.end);
        self.drive(which, Drive::Voltage(Voltage::from_uv(output)), cx);
        Ok((now < end).then(|| cx.clock.edge_at_or_after(end)))
    }

    /// The voltage of the reference that VREFSEL selects.
    fn reference(&self, cx: &BusCx) -> Result<Reference, PeripheralFault> {
        let Rails { vcc, gnd } = self.wiring.rails;
        let Some(vcc) = cx.nets.voltage(vcc, gnd) else {
            return refused("the DAC with no voltage known for VCC");
        };
        if vcc < LEAST_VCC {
            return undefined("the DAC with VCC below 2.2 V");
        }
        let Some(vrefbuf) = self.wiring.vrefbuf.as_ref().filter(|_| self.cr2 & VREFSEL != 0) else {
            return match cx.nets.voltage(self.wiring.reference, gnd) {
                None => refused("the DAC with no voltage known for VREFP"),
                // A microvolt is less than anything here is known to.
                Some(volts) if !(1.8 - 1e-6..=vcc + 1e-6).contains(&volts) => {
                    undefined("the DAC with VREFP below 1.8 V or above VCC")
                }
                Some(volts) => Ok(Reference::At(volts)),
            };
        };
        if vcc < LEAST_VCC_ON_VREFBUF {
            return undefined("the DAC on VREFBUF with VCC below 2.8 V");
        }
        match self.vrefbuf {
            None => undefined("the DAC on VREFBUF with VREFBUF_EN clear"),
            Some((VREFBUF_SELECT, since)) if cx.time() < since + vrefbuf.start_up => {
                Ok(Reference::From(since + vrefbuf.start_up))
            }
            Some((VREFBUF_SELECT, _)) => Ok(Reference::At(vrefbuf.volts)),
            Some(_) => undefined("the DAC on VREFBUF at another voltage than 2.5 V"),
        }
    }

    /// Whether an output with `cr` is on its pin with the buffer, on it without
    /// and inside the chip.
    fn places(&self, cr: u32) -> [bool; 3] {
        if !self.traits.is_l090 {
            return match cr & (DACCEN | BOFF) {
                0 => [true, false, false],
                BOFF => [false, true, false],
                _ => [false, false, true],
            };
        }
        // Section 13.3.13 of the PY32L090's manual.
        let is_inside = self.cr2 & INTEREN != 0;
        if cr & BOFF == 0 {
            [true, false, cr & DACCEN != 0]
        } else {
            [false, !is_inside, is_inside]
        }
    }

    /// Drive the output of channel `which` where DAC_CR has it.
    fn drive(&mut self, which: usize, output: Drive, cx: &mut BusCx) {
        let places = self.places(self.cr(which));
        let drivers = self.wiring.outputs[which].drivers;
        let driven = iter::zip(&mut self.channels[which].driven, drivers).enumerate();
        for (index, (driven, driver)) in driven {
            let drive = if places[index] { output } else { Drive::HighZ };
            if *driven != Some(drive) {
                *driven = Some(drive);
                cx.drive(driver, drive);
            }
        }
    }

    /// Have the crossings wake the function once VREFP, or VCC, is another.
    fn supply_watch(&mut self, cx: &mut BusCx) {
        let (reference, gnd) = (self.wiring.reference, self.wiring.rails.gnd);
        let volts = self.is_on().then(|| cx.nets.voltage(reference, gnd)).flatten();
        let volts = volts.map(microvolts);
        if self.watched == volts {
            return;
        }
        self.watched = volts;
        for (crossing, aside) in iter::zip(self.wiring.supply, [-10, 10]) {
            match volts {
                Some(volts) => {
                    cx.crossing_aim(crossing, reference, gnd, Voltage::from_uv(volts + aside));
                }
                // What never changes.
                None => cx.crossing_aim(crossing, gnd, gnd, Voltage::from_volts(1)),
            }
        }
    }

    // ---- the interrupt ----

    fn interrupts_now(&self) -> bool {
        // At the place of DMAUDRx.
        self.sr & self.cr & both([DMAUDRIE; 2]) != 0
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if self.interrupts_now() != before && self.changed_at != cycle {
            (self.interrupted_before, self.changed_at) = (before, cycle);
        }
        result
    }

    // ---- registers ----

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.traits.is_l090 {
            if value & BUF_CAL != 0 {
                return refused("the calibration of the DAC by its buffer (DAC_CR1 BUF_CAL)");
            }
            if value >> 16 != 0 {
                return refused(RESERVED);
            }
            if value & (EN | BOFF | DACCEN) == EN | BOFF | DACCEN {
                return undefined("the DAC on with BOFF and DACCEN, which has no output");
            }
        }
        if value & !both([CR_BITS; 2]) != 0 {
            return refused(RESERVED);
        }
        let before = [0, 1].map(|which| self.cr(which));
        let after = [0, 1].map(|which| value >> (16 * which) & CR_BITS);
        for (before, after) in iter::zip(before, after) {
            if before & EN != 0 && (before ^ after) & (TSEL | MAMP) != 0 {
                return undefined("a change of TSELx or MAMPx in DAC_CR while ENx is set");
            }
            match after & TSEL {
                _ if after & TEN == 0 => {}
                EXTI_9 => return refused("EXTI line 9 as the DAC's trigger"),
                select if select >> 3 == 0b101 => return refused("a reserved TSELx in DAC_CR"),
                _ => {}
            }
        }
        self.cr = value;
        for (which, (before, after)) in iter::zip(before, after).enumerate() {
            let changed = before ^ after;
            let seen = self.trigger(which).map(|net| cx.nets.cursor(net, cx.time()));
            let channel = &mut self.channels[which];
            if changed & (TEN | TSEL) != 0 {
                channel.seen = seen;
            }
            if changed & EN != 0 {
                channel.ready = (after & EN != 0).then(|| cx.time() + self.wiring.wake_up);
                channel.stale = channel.dor != channel.converted;
                channel.motion = None;
            }
            if after & DMAEN == 0 {
                channel.requesting = false;
            }
            if changed & WAVE != 0 {
                channel.wave = Wave::default();
            }
            if before & !after & TEN != 0 {
                channel.wave = Wave::default();
                self.start(which, cx.time(), AFTER_WRITE, Source::Write, cx);
            }
        }
        let hold = if value & both([EN | TEN; 2]) != 0 {
            Hold::Unstoppable("stopping the clock of a DAC that is on")
        } else {
            Hold::Idle
        };
        gate::hold_tell(self.gate, hold, cx);
        Ok(())
    }

    fn dhr_write(&mut self, which: usize, dhr: u16, cx: &mut BusCx) {
        let cr = self.cr(which);
        let channel = &mut self.channels[which];
        if channel.dhr != dhr {
            channel.dhr = dhr;
            channel.wave = Wave::default();
            if self.traits.has_an1033 && cr & TEN != 0 && cr & WAVE != 0 {
                let by = "a change of DAC_DHRx while WAVEx makes a wave";
                cx.report(Finding::erratum(cx.time(), by));
            }
        }
        if cr & TEN == 0 {
            self.start(which, cx.time(), AFTER_WRITE, Source::Write, cx);
        }
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_absent(offset) {
            return Err(self.names.no_model(offset));
        }
        for (which, registers) in reg::DHR.iter().enumerate() {
            if let Some(form) = registers.iter().position(|&at| at == offset) {
                self.dhr_write(which, unaligned(value, form)?, cx);
                return Ok(());
            }
        }
        if let Some(form) = reg::DHRD.iter().position(|&at| at == offset) {
            let [first, second] = match form {
                2 => [value & 0xFF, value >> 8],
                _ => [value & 0xFFFF, value >> 16],
            };
            let values = [unaligned(first, form)?, unaligned(second, form)?];
            for (which, dhr) in values.into_iter().enumerate() {
                self.dhr_write(which, dhr, cx);
            }
            return Ok(());
        }
        match offset {
            reg::CR => self.cr_write(value, cx)?,
            reg::CALR if self.traits.is_l090 => {
                if value != 0 {
                    return refused("the trimming of the DAC's offset (DAC_CALR)");
                }
            }
            reg::SWTRIGR => {
                let triggers = if self.traits.is_l090 { SWTRIG } else { 0b11 };
                let settings = if self.traits.is_l090 { VREFSEL | INTEREN } else { 0 };
                if value & !(triggers | settings) != 0 {
                    return refused(RESERVED);
                }
                self.cr2 = value & settings;
                let value = value & triggers;
                for which in (0..2).filter(|which| value >> which & 1 != 0) {
                    if self.cr(which) & (TEN | TSEL) != TEN | SOFTWARE {
                        return undefined("SWTRIGx without TENx and TSELx for it in DAC_CR");
                    }
                    self.channels[which].software = true;
                    self.start(which, cx.time(), AFTER_SWTRIG, Source::Software, cx);
                }
            }
            reg::SR => {
                let second = if self.traits.is_l090 { 0 } else { DMAUDR };
                if value & !both([DMAUDR, second]) != 0 {
                    return refused(RESERVED);
                }
                self.sr &= !value;
            }
            // Read-only.
            offset if reg::DOR.contains(&offset) => {}
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Whether `offset` has a register for the second channel, and the chip has
    /// one channel.
    fn is_absent(&self, offset: u32) -> bool {
        let is_second =
            offset == reg::DOR[1] || reg::DHR[1].contains(&offset) || reg::DHRD.contains(&offset);
        self.traits.is_l090 && is_second
    }

    /// The offset of the register that an access is to.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the DAC with its clock disabled in RCC_APBENR1");
        }
        if size != Size::Word {
            return refused("a byte or half-word access to a DAC register");
        }
        Ok(addr - self.base)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        if self.is_absent(offset) {
            return Err(self.names.no_model(offset));
        }
        self.catch_up(cx)?;
        let dhr = |form| self.channels.each_ref().map(|channel| aligned(channel.dhr, form));
        for (which, registers) in reg::DHR.iter().enumerate() {
            if let Some(form) = registers.iter().position(|&at| at == offset) {
                return Ok(dhr(form)[which]);
            }
        }
        if let Some(which) = reg::DOR.iter().position(|&at| at == offset) {
            return Ok(u32::from(self.channels[which].dor));
        }
        match offset {
            reg::CR => Ok(self.cr),
            reg::SWTRIGR => {
                let [first, second] =
                    self.channels.each_ref().map(|channel| u32::from(channel.software));
                Ok(first | second << 1 | self.cr2)
            }
            _ if offset == reg::DHRD[2] => {
                let [first, second] = dhr(2);
                Ok(first | second << 8)
            }
            _ if offset == reg::DHRD[0] => Ok(both(dhr(0))),
            _ if offset == reg::DHRD[1] => Ok(both(dhr(1))),
            reg::SR => Ok(self.sr),
            reg::CALR if self.traits.is_l090 => Ok(0),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        self.catch_up(cx)?;
        self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx))?;
        self.catch_up(cx)?;
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && (self.is_on() || self.cr & both([TEN; 2]) != 0) {
            return undefined("Stop mode with the DAC on");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        let channels = [0, 1].map(|which| {
            let Channel { driven, requested, acknowledged, .. } = self.channels[which].clone();
            Channel { driven, requested, acknowledged, ..Channel::default() }
        });
        let (watched, vrefbuf) = (self.watched, self.vrefbuf);
        self.clone_from(initial);
        self.vrefbuf = vrefbuf;
        (self.channels, self.watched) = (channels, watched);
        self.catch_up(cx)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
