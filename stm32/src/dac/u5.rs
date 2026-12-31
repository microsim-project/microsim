//! DAC1, the digital-to-analogue converter of the STM32U5: RM0456 rev 7
//! chapter 35, with the limits of DS14216 rev 5 tables 115 and 116.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function wakes when a channel is triggered, its
//! output settles, or what it depends on changes.
//!
//! Each of the two channels has its data in DHR, whichever register it was
//! written to, and converts DOR. DHR goes to DOR (section 35.4.6):
//!
//! - one HCLK cycle after a write of it, without a trigger
//! - one after SWTRIGx
//! - three after a rising edge of the trigger that TSELx selects (table 342),
//!   or as many as table 344 has for HFSEL
//!
//! As many cycles have to pass from one update to the next. An update or a
//! write of the data before that is a fault, as "the peripheral behavior is
//! unpredictable" then. With HFSEL too low for the clock, or with triggers
//! less than 1 µs apart (table 339), there is a finding.
//!
//! With the HSI16 or MSIK as its kernel clock (RCC_CCIPR3's ADCDACSEL), a
//! trigger's cycles are those of table 344 of that clock, from its first edge
//! at or after the trigger. DOR changes at the first edge of HCLK then.
// TODO: measure on hardware how many edges of the kernel clock pass.
//!
//! With WAVEx, each trigger adds noise or a triangle wave to DHR (sections
//! 35.4.10 and 35.4.11). The sum stops at 4095, as it is "without overflow".
//! With SINFORMATx, the data is signed (table 343).
//!
//! With DMAENx, a trigger that is not SWTRIGx requests an item on the signal
//! `<name>_CH1_DMA` or `<name>_CH2_DMA` as it loads DOR. If the last request is
//! not served by then it makes none, and sets DMAUDRx. With DMADOUBLEx, each
//! request is for two data, and the second trigger converts the other one, DORB
//! (section 35.4.9).
//!
//! The output is VREF+ × DOR / 4096. VREF+ is VDDA on a package that has both
//! on a pin. On another it is 1.6 V to VDDA, and anything else is undefined.
//! MODEx puts it on PA4 or PA5, which have to be in analog mode, on the signal
//! of [`OUTPUTS`] for the other peripherals, or on both. It goes through the
//! buffer, with which it is within 0.2 V of either supply, or without it
//! through 16 kΩ, the most that table 115 gives. The buffer has a load of 5 kΩ
//! or more: a larger current is a finding.
//!
//! The channel is ready tWAKEUP after ENx, and its output unknown until then.
//! Data and triggers before DACxRDY are a finding, and so are those that
//! follow within the longest tWAKEUP without a look at it, as another chip may
//! not be ready. tSETTLING is for a step of the whole range, and the output
//! takes a part of it for a smaller one. It goes to its new voltage at once
//! when that time is over, or where the next step comes first, as far as it
//! got.
//!
//! # Sample and hold mode
//!
//! With MODEx's third bit, the channel charges a capacitor and lets go of it
//! for the time THOLDx, with the LSI or the LSE as its clock, which has to run.
//! The model has the capacitor hold its voltage, so nothing is seen of the
//! three phases. It is the one inside the chip with MODEx 111, and otherwise
//! one on the pin, without which the output is a fault. The nets give no
//! voltage for a pin with a capacitor. The output is unknown until the
//! capacitor is charged, by table 345 or tSAMP. A sample phase that is shorter
//! is a fault. BWSTx is set for three periods of the clock after ENx, and after
//! a write of TSAMPLEx, which is ignored meanwhile.
// TODO: find out how far the voltage falls while it is held, for which the
// documents have no leakage inside the chip.
//!
//! # Calibration
//!
//! The buffer's offset is trimmed as the chip comes, and OTRIMx has that after
//! a reset. With CENx, the output is off, and CAL_FLAGx is set from the right
//! OTRIMx up. It takes tTRIM, 50 µs, after a write of either, and is not read
//! before that. The model has no voltage for a buffer with another OTRIMx.
// TODO: measure on hardware what CAL_FLAGx reads without CENx (the model: 0).
//!
//! # Stop mode
//!
//! In Stop 0 to Stop 2, the outputs stay as they are. A trigger there needs the
//! autonomous mode, AUTOMODE, which works in the sample and hold mode only,
//! with DAC1AMEN of RCC_SRDAMR, and with the HSI16 or MSIK as kernel clock
//! (sections 35.4.16 and 11.8.48). It then has the bus clocks start, and
//! converts as above in cycles of HCLK. They run until the DMA has served the
//! request.
// TODO: measure on hardware how long that takes, and whether the kernel clock
// has to start for it too.
//!
//! # Not modelled, and a fault
//!
//! - SWTRIGx or data without a trigger with DMADOUBLEx, and the dual registers,
//!   of whose use with it section 35.4.9 says nothing
//! - a wave with SINFORMATx or DMADOUBLEx
//! - SWTRIGx without TENx and TSELx that select it
//! - TSELx, MAMPx or a mode bit changed while ENx is set, which the manual
//!   rules out where it does not have the change ignored
//! - a channel that is on with VDDA isolated (PWR_SVMCR's ASV clear) or below
//!   1.6 V
//! - stopping the clock of the DAC with a trigger enabled
//! - Stop 3 with a channel on. DS14216 rev 5 table 9 has "DAC1 (2 static
//!   channels)" there, and RM0456 rev 7 table 100 nothing.

use std::iter;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{
    Cursor, Drive, DriverId, Electrical, Element, InputId, Level, NetId,
};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, FindingKind, PeripheralFault};

use super::{MOST, Motion, Wave};
use crate::dma::u5::lpdma_line;
use crate::dmamux::{acknowledge_of, request_of};
use crate::gate::{self, Gate, Hold, InStop};
use crate::limits::{StartUp, Started, least, longest};
use crate::pwr::u5::ASV_SET;
use crate::pwr::u5::stop::{STOP_2, hclk_of};
use crate::rcc::u5::kernels::{self, AdcDac, Source, autonomous};
use crate::trigger::{Input, Triggers};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, gpio};

/// Offsets of the registers: section 35.7.
pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SWTRGR: u32 = 0x04;
    /// DAC_DHR12Rx, DAC_DHR12Lx and DAC_DHR8Rx of each channel.
    pub const DHR: [[u32; 3]; 2] = [[0x08, 0x0C, 0x10], [0x14, 0x18, 0x1C]];
    /// DAC_DHR12RD, DAC_DHR12LD and DAC_DHR8RD, for both channels.
    pub const DHRD: [u32; 3] = [0x20, 0x24, 0x28];
    pub const DOR: [u32; 2] = [0x2C, 0x30];
    pub const SR: u32 = 0x34;
    pub const CCR: u32 = 0x38;
    pub const MCR: u32 = 0x3C;
    pub const SHSR: [u32; 2] = [0x40, 0x44];
    pub const SHHR: u32 = 0x48;
    pub const SHRR: u32 = 0x4C;
    pub const AUTOCR: u32 = 0x54;
}

// DAC_CR (section 35.7.1), for channel 1. Those of channel 2 are 16 bits up, as
// in the other registers for both.
pub const EN: u32 = 1 << 0;
pub const TEN: u32 = 1 << 1;
pub const TSEL: u32 = 0xF << 2;
pub const WAVE: u32 = 0b11 << 6;
pub const MAMP: u32 = 0xF << 8;
pub const DMAEN: u32 = 1 << 12;
pub const DMAUDRIE: u32 = 1 << 13;
pub const CEN: u32 = 1 << 14;
const CR_BITS: u32 = 0x7FFF;

/// WAVE for noise and for a triangle wave.
pub const NOISE: u32 = 0b01 << 6;
pub const TRIANGLE: u32 = 0b10 << 6;

// DAC_SR, section 35.7.14.
pub const RDY: u32 = 1 << 11;
pub const DORSTAT: u32 = 1 << 12;
pub const DMAUDR: u32 = 1 << 13;
pub const CAL_FLAG: u32 = 1 << 14;
pub const BWST: u32 = 1 << 15;

// DAC_MCR, section 35.7.16.
pub const MODE: u32 = 0b111;
/// The modes without the buffer.
const UNBUFFERED: u32 = 0b010;
/// The sample and hold modes.
pub const HOLDS: u32 = 0b100;
pub const DMADOUBLE: u32 = 1 << 8;
pub const SINFORMAT: u32 = 1 << 9;
pub const HFSEL: u32 = 0b11 << 14;

const OTRIM: u32 = 0x1F;
const TIMES: u32 = 0x3FF;
const REFRESH: u32 = 0xFF;
pub const AUTOMODE: u32 = 1 << 22;

/// The registers, with the reset values of section 35.7. That of DAC_CCR is
/// the trimming of the chip.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "SWTRGR", offset: reg::SWTRGR, reset: Some(0) },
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
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: None },
    ModelledRegister { name: "MCR", offset: reg::MCR, reset: Some(0) },
    ModelledRegister { name: "SHSR1", offset: reg::SHSR[0], reset: Some(0) },
    ModelledRegister { name: "SHSR2", offset: reg::SHSR[1], reset: Some(0) },
    ModelledRegister { name: "SHHR", offset: reg::SHHR, reset: Some(0x0001_0001) },
    ModelledRegister { name: "SHRR", offset: reg::SHRR, reset: Some(0x0001_0001) },
    ModelledRegister { name: "AUTOCR", offset: reg::AUTOCR, reset: Some(0) },
];

/// The outputs of the channels for the other peripherals of the chip, dac_out1
/// and dac_out2.
pub const OUTPUTS: [&str; 2] = ["DAC1_DAC_OUT1", "DAC1_DAC_OUT2"];

/// The additional functions of the outputs.
const PINS: [&str; 2] = ["DAC1_OUT1", "DAC1_OUT2"];

/// The triggers by TSELx: table 342.
const TRIGGERS: &[(u32, Input)] = &[
    (1, Input::Signal("TIM1_TRGO")),
    (2, Input::Signal("TIM2_TRGO")),
    (3, Input::Signal("TIM4_TRGO")),
    (4, Input::Signal("TIM5_TRGO")),
    (5, Input::Signal("TIM6_TRGO")),
    (6, Input::Signal("TIM7_TRGO")),
    (7, Input::Signal("TIM8_TRGO")),
    (8, Input::Signal("TIM15_TRGO")),
    (11, Input::Signal("LPTIM1_CH1")),
    (12, Input::Signal("LPTIM3_CH1")),
    (13, Input::Exti(9)),
];

/// Table 344: the cycles from a trigger to DOR and between two updates, by
/// HFSEL, of HCLK and of another kernel clock.
const LATENCY: [[u64; 3]; 2] = [[3, 5, 7], [4, 5, 6]];
/// What HFSEL allows no clock above, in hertz. Table 344 has "< 80 MHz" and
/// "≥ 160 MHz", but section 35.7.16 ">160MHz" and section 35.4.6 "faster than
/// 80 MHz", as ST's HAL has it.
const FASTEST: [u64; 2] = [80_000_000, 160_000_000];
/// The least time between triggers: table 339, 1 Msps.
const TRIGGER_PERIOD: Time = Time::from_us(1);

/// OTRIM1 and OTRIM2 as this chip comes. Neither is in a document, as they
/// differ from chip to chip.
pub const TRIMS: [u32; 2] = [0x0E, 0x11];

/// The least VDDA, in volts: DS14216 table 115.
const LEAST_VDDA: f64 = 1.6;
/// The least VREF+, and how near two voltages are that count as the same.
const LEAST_VREF: f64 = 1.6;
const NEAR: f64 = 1e-6;
/// How near the buffer's output gets to either supply, in microvolts.
const BUFFERED: i64 = 200_000;

/// The periods of the clock of the sample and hold mode for which BWSTx is
/// set: "about 3".
const WRITING: u64 = 3;

/// The output with the buffer. DS14216 does not give its resistance. The most
/// current is that of 3.4 V, the highest output, at 5 kΩ.
const BUFFER: Electrical = Electrical {
    low: 1.0,
    high: 1.0,
    max_sink: 0.000_68,
    max_source: 0.000_68,
    ..Electrical::PLACEHOLDER
};

/// An output through `ohms`: RO, or RBON or RBOFF at 2.0 V.
const fn through(ohms: f64) -> Electrical {
    Electrical { low: ohms, high: ohms, ..Electrical::PLACEHOLDER }
}

/// RBON and RBOFF at a VDDA of 2.7 V and below, and the fixed part of table
/// 345's tSAMP, in seconds.
const RBON: [f64; 2] = [1_500.0, 2_500.0];
const RBOFF: [f64; 2] = [16_500.0, 17_500.0];
const SAMPLING: [f64; 2] = [7e-6, 3e-6];

const BY: &str = "a trigger or data for a DAC channel that is not ready yet";
const RESERVED: &str = "a reserved bit or value of a DAC register";

/// Add the DAC.
///
/// # Panics
///
/// If the description lacks what it needs.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the DAC has one interrupt") };
    let base = description.base;
    let triggers = [0, 1].map(|which| {
        // Any two addresses of the DAC's own do.
        Triggers::new(base + which, "the DAC's trigger", TRIGGERS, cx)
    });
    let regs = Regs {
        base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wiring: Wiring::new(name, chip, cx).map(Arc::new),
        cr: 0,
        udr: 0,
        ccr: both(TRIMS),
        mcr: 0,
        shsr: [0; 2],
        shhr: 0x0001_0001,
        shrr: 0x0001_0001,
        autocr: 0,
        channels: triggers.map(Channel::new),
        watched: [None; 2],
        interrupted_before: false,
        changed_at: 0,
        in_stop: InStop::default(),
        users: Vec::new(),
    };
    let last = base + description.size - 1;
    cx.builder.peripheral(name, base, last, Async::new(regs, behaviour));
}

/// What the DAC is connected to, on a chip with rails.
struct Wiring {
    outputs: [Output; 2],
    gnd: NetId,
    vdda: NetId,
    vref: NetId,
    /// Two for each of VDDA and VREF+ that see it move.
    supply: [[InputId; 2]; 2],
    asv: NetId,
    /// Low while the bus clocks are off in Stop mode.
    hclk: NetId,
    /// By whether the buffer is off.
    wake_up: [StartUp; 2],
    settling: [Time; 2],
    /// tSAMP inside the chip: this chip's, and the longest.
    sampling: StartUp,
    trimming: Time,
}

/// What a channel is connected to.
struct Output {
    /// The net and the pad of the pin.
    net: NetId,
    pad: (char, usize),
    /// The pin with the buffer and without, the same in the sample and hold
    /// mode, and the signal inside the chip.
    drivers: [DriverId; 5],
    request: DriverId,
    /// Those of the GPDMA and of the LPDMA.
    acknowledges: [NetId; 2],
}

impl Wiring {
    fn new(name: &str, chip: &Description, cx: &mut Context) -> Option<Wiring> {
        let rails = cx.sim.rails(cx.sim.component())?;
        let outputs = [0, 1].map(|which| {
            let pad = chip.pad_of(PINS[which]).expect("the package has the DAC's outputs");
            let (net, inside) = (cx.pin(pad), cx.signal(OUTPUTS[which]));
            let signal = request_of(name, ["CH1", "CH2"][which]);
            let request = cx.signal(&signal);
            let mut driver = |net, electrical| cx.sim.driver_add(net, electrical);
            Output {
                net,
                pad: gpio(pad).expect("a GPIO"),
                drivers: [
                    driver(net, BUFFER),
                    driver(net, through(16_000.0)),
                    driver(net, through(RBON[1])),
                    driver(net, through(RBOFF[1])),
                    driver(inside, Electrical::PLACEHOLDER),
                ],
                request: driver(request, Electrical::PLACEHOLDER),
                acknowledges: [acknowledge_of(&signal), acknowledge_of(&lpdma_line(&signal))]
                    .map(|name| cx.signal(&name)),
            }
        });
        let (gnd, vdda) = (rails.gnd, cx.vdda.unwrap_or(rails.vcc));
        let mut crossing = || cx.sim.nets_mut().crossing_add_movable(gnd, gnd, 1.0, Time::ZERO);
        let supply = [[crossing(), crossing()], [crossing(), crossing()]];
        let vref = cx.reference(chip).unwrap_or(rails.vcc);
        Some(Wiring {
            outputs,
            gnd,
            vdda,
            vref,
            supply,
            asv: cx.signal(ASV_SET),
            hclk: cx.signal(&hclk_of(name)),
            wake_up: ["tWAKEUP(ON)", "tWAKEUP(OFF)"].map(|symbol| StartUp::of(chip, symbol, cx)),
            settling: ["tSETTLING(ON)", "tSETTLING(OFF)"].map(|symbol| cx.time(symbol)),
            sampling: StartUp { chip: cx.time("tSAMP"), longest: longest(chip, "tSAMP") },
            trimming: least(chip, "tTRIM"),
        })
    }
}

/// Load and convert, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    let Some(wiring) = cx.regs(|regs| regs.wiring.clone()) else { return };
    let acknowledges = wiring.outputs.each_ref().map(|output| output.acknowledges);
    loop {
        let wake = cx.access(|regs, bus| {
            regs.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let (is_on, triggers) = cx.regs(|regs| {
            (regs.is_on(), regs.channels.each_ref().map(|channel| channel.triggers.net()))
        });
        let analog = [wiring.vdda, wiring.vref, wiring.asv].into_iter().filter(|_| is_on);
        let nets =
            triggers.into_iter().flatten().chain(acknowledges.into_iter().flatten()).chain(analog);
        first(
            [cx.written(), cx.clock_changed(), cx.changed(wiring.hclk)]
                .into_iter()
                .chain(wake.map(|cycle| cx.until(cycle)))
                .chain(nets.map(|net| cx.changed(net))),
        )
        .await;
    }
}

/// What loads DOR.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum By {
    Write,
    Software,
    Hardware,
}

/// A channel, but for its bits in the registers for both.
#[derive(Clone)]
struct Channel {
    /// DHR and DHRB, and DOR and DORB.
    dhr: [u16; 2],
    dor: [u16; 2],
    /// With DMADOUBLEx, DORB is converted, or is to be at the next trigger.
    is_second: bool,
    has_second: bool,
    wave: Wave,
    triggers: Triggers,
    /// The loads of DOR to come, by cycle.
    loads: Vec<(u64, By)>,
    /// The cycle at which it may be updated again.
    free_at: u64,
    /// A trigger that waits for the bus clocks in Stop mode.
    waiting: bool,
    triggered: Option<Time>,
    /// Since when it is on.
    enabled: Option<Time>,
    /// The firmware has seen DACxRDY, or was told of not having.
    has_waited: bool,
    /// When OTRIMx or CENx was last written.
    trimmed_at: Time,
    /// Until when BWSTx is set.
    writing_until: Time,
    /// The output, once it is awake.
    motion: Option<Motion>,
    /// What [`Output::drivers`] were last driven to.
    driven: [Option<Drive>; 5],
    /// The DMA request, its level as last driven, and how far the acknowledges
    /// were followed.
    requesting: bool,
    requested: Option<bool>,
    acknowledged: [Cursor; 2],
}

impl Channel {
    fn new(triggers: Triggers) -> Channel {
        Channel {
            dhr: [0; 2],
            dor: [0; 2],
            is_second: false,
            has_second: false,
            wave: Wave::default(),
            triggers,
            loads: Vec::new(),
            free_at: 0,
            waiting: false,
            triggered: None,
            enabled: None,
            has_waited: false,
            trimmed_at: Time::ZERO,
            writing_until: Time::ZERO,
            motion: None,
            driven: [None; 5],
            requesting: false,
            requested: None,
            acknowledged: [Cursor::START; 2],
        }
    }

    /// What the converter has.
    fn data(&self) -> u16 {
        self.dor[usize::from(self.is_second)]
    }
}

/// The registers, and the channels behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Option<Arc<Wiring>>,
    cr: u32,
    /// DMAUDRx, in their places in DAC_SR.
    udr: u32,
    ccr: u32,
    mcr: u32,
    shsr: [u32; 2],
    shhr: u32,
    shrr: u32,
    autocr: u32,
    channels: [Channel; 2],
    /// The VDDA and the VREF+ that the crossings watch, in microvolts.
    watched: [Option<i64>; 2],
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
    in_stop: InStop,
    /// The clocks that RCC has to keep for it.
    users: Vec<Source>,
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

/// Channel `which`'s 16 bits of a register for both.
fn half(value: u32, which: usize) -> u32 {
    value >> (16 * which) & 0xFFFF
}

/// DHR as DAC_DHR12Rx, DAC_DHR12Lx and DAC_DHR8Rx have it, and where they have
/// DHRB, from bit 0.
fn aligned(dhr: u16, form: usize) -> u32 {
    let dhr = u32::from(dhr);
    [dhr, dhr << 4, dhr >> 4][form]
}
const SECOND: [u32; 3] = [16, 16, 8];

/// The opposite, for a `value` without other bits. The lowest four of the
/// left-aligned form are ignored in signed data (section 35.4.5).
fn unaligned(value: u32, form: usize, is_signed: bool) -> Result<u16, PeripheralFault> {
    let left = if is_signed { 0xFFFF } else { 0xFFF0 };
    let (bits, dhr) = [(0xFFF, value), (left, value >> 4), (0xFF, value << 4)][form];
    if value & !bits != 0 {
        return refused(RESERVED);
    }
    Ok(dhr as u16)
}

impl Regs {
    /// The bits of DAC_CR of channel `which`, as channel 1 has them.
    fn cr(&self, which: usize) -> u32 {
        half(self.cr, which)
    }

    fn mcr(&self, which: usize) -> u32 {
        half(self.mcr, which) & !HFSEL
    }

    fn is_on(&self) -> bool {
        self.channels.iter().any(|channel| channel.enabled.is_some())
    }

    fn wiring(&self) -> Arc<Wiring> {
        self.wiring.clone().expect("a chip without rails has no access to the DAC")
    }

    /// When channel `which`, on since `since`, is ready.
    fn ready(&self, which: usize, since: Time) -> Started {
        let is_unbuffered = self.mcr(which) & UNBUFFERED != 0;
        Started::after(since, self.wiring().wake_up[usize::from(is_unbuffered)])
    }

    // ---- the data ----

    /// Do what is due by the cycle being processed. The next cycle at which
    /// something is.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let result = self.noting(cx.cycle, |regs| {
            [0, 1].into_iter().try_for_each(|which| regs.follow(which, cx))
        });
        result?;
        self.supply_watch(cx);
        let mut wake = None;
        for which in [0, 1] {
            wake = wake.into_iter().chain(self.convert(which, cx)?).min();
            let loads = self.channels[which].loads.iter().map(|&(cycle, _)| cycle);
            wake = wake.into_iter().chain(loads).min();
        }
        self.bus_ask(cx);
        Ok(wake)
    }

    /// Follow what triggers channel `which` and what serves its DMA request,
    /// and load DOR.
    fn follow(&mut self, which: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let wiring = self.wiring();
        let output = &wiring.outputs[which];
        let channel = &mut self.channels[which];
        for (&net, seen) in iter::zip(&output.acknowledges, &mut channel.acknowledged) {
            if cx.nets.changes_since(net, seen, cx.time()).next().is_some() {
                channel.requesting = false;
            }
        }
        // Before a trigger at this cycle.
        self.load(which, cx.cycle)?;
        let edges = self.channels[which].triggers.take_times(cx)?;
        let is_clocked = cx.nets.level(wiring.hclk) != Level::Low;
        for edge in edges {
            if is_clocked {
                self.start(which, edge, By::Hardware, cx)?;
            } else if self.autocr & AUTOMODE == 0 {
                return undefined("a trigger of the DAC in Stop mode without AUTOMODE");
            } else if std::mem::replace(&mut self.channels[which].waiting, true) {
                return undefined(TOO_SOON);
            }
        }
        if is_clocked && std::mem::take(&mut self.channels[which].waiting) {
            self.start(which, cx.time(), By::Hardware, cx)?;
        }
        let channel = &mut self.channels[which];
        if channel.requested != Some(channel.requesting) {
            channel.requested = Some(channel.requesting);
            cx.drive(output.request, if channel.requesting { Drive::High } else { Drive::Low });
        }
        Ok(())
    }

    /// Load DOR where that is due by `cycle`.
    fn load(&mut self, which: usize, cycle: u64) -> Result<(), PeripheralFault> {
        let loads = &mut self.channels[which].loads;
        let due: Vec<By> = loads.iter().filter(|(at, _)| *at <= cycle).map(|&(_, by)| by).collect();
        loads.retain(|(at, _)| *at > cycle);
        due.into_iter().try_for_each(|by| self.dor_load(which, by))
    }

    fn dor_load(&mut self, which: usize, by: By) -> Result<(), PeripheralFault> {
        let (cr, mcr) = (self.cr(which), self.mcr(which));
        let is_double = mcr & DMADOUBLE != 0;
        let channel = &mut self.channels[which];
        if is_double && by != By::Hardware {
            return refused("data for the DAC with DMADOUBLEx but no hardware trigger");
        }
        channel.is_second = std::mem::take(&mut channel.has_second);
        if channel.is_second {
            return Ok(());
        }
        let [first, second] = channel.dhr;
        let amplitude = Wave::amplitude((cr & MAMP) >> 8);
        let wave = match cr & WAVE {
            _ if by == By::Write => 0,
            NOISE => channel.wave.noise(amplitude),
            TRIANGLE => channel.wave.triangle(amplitude),
            _ => 0,
        };
        // Table 343.
        let sign = if mcr & SINFORMAT != 0 { 0x800 } else { 0 };
        channel.dor[0] = (first + wave).min(MOST) ^ sign;
        if is_double {
            channel.dor[1] = second ^ sign;
            channel.has_second = true;
        }
        if by == By::Hardware && cr & DMAEN != 0 {
            if channel.requesting {
                self.udr |= DMAUDR << (16 * which);
            }
            channel.requesting = true;
        }
        Ok(())
    }

    /// Have DOR of channel `which` loaded after a trigger at `time`, or a write
    /// of DHR.
    fn start(
        &mut self,
        which: usize,
        time: Time,
        by: By,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.ready_check(which, cx);
        let channel = &mut self.channels[which];
        if by != By::Write
            && let Some(last) = channel.triggered.replace(time)
            && time - last < TRIGGER_PERIOD
        {
            let (kind, by) = (FindingKind::ClockFrequency, "the DAC, triggered within 1 us");
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        self.free_check(which, time, cx)?;
        let free_at = self.latency(time, cx)?;
        let load_at = match by {
            By::Hardware => free_at,
            By::Write | By::Software => cx.clock.edge_at_or_after(time) + 1,
        };
        let channel = &mut self.channels[which];
        channel.free_at = free_at;
        channel.loads.push((load_at, by));
        Ok(())
    }

    /// Refuse an update of channel `which` too soon after the last.
    fn free_check(&self, which: usize, time: Time, cx: &BusCx) -> Result<(), PeripheralFault> {
        if cx.clock.edge_at_or_after(time) < self.channels[which].free_at {
            return undefined(TOO_SOON);
        }
        Ok(())
    }

    /// The cycle at which a trigger at `time` loads DOR, and from which it may
    /// be updated again: table 344.
    fn latency(&self, time: Time, cx: &mut BusCx) -> Result<u64, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let hfsel = ((self.mcr & HFSEL) >> 14) as usize;
        let is_stopped = shared.oscillators_stopped;
        let clock = if is_stopped { Some(AdcDac::Hclk) } else { AdcDac::at(time, shared) };
        let Some(clock) = clock else {
            return refused("the DAC with its kernel clock (ADCDACSEL) off");
        };
        let cycles = LATENCY[usize::from(!matches!(clock, AdcDac::Hclk))][hfsel];
        let hz = clock.hz(cx);
        let updated = clock.edge(clock.edge_at_or_after(time, cx) + cycles, cx);
        let free_at = cx.clock.edge_at_or_after(updated);
        if FASTEST.get(hfsel).is_some_and(|&fastest| hz > fastest) {
            let (kind, by) = (FindingKind::ClockFrequency, "the DAC, whose HFSEL is too low");
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        Ok(free_at)
    }

    /// Report data or a trigger for channel `which` while it may not be ready.
    fn ready_check(&mut self, which: usize, cx: &mut BusCx) {
        let Some(since) = self.channels[which].enabled else { return };
        let latest = self.ready(which, since).latest;
        let channel = &mut self.channels[which];
        if !channel.has_waited && cx.time() < latest {
            cx.report(Finding::busy(cx.time(), BY));
        }
        channel.has_waited = true;
    }

    /// Ask for the bus clocks in Stop mode while a trigger or a DMA request
    /// needs them.
    fn bus_ask(&mut self, cx: &mut BusCx) {
        let asks = self.autocr & AUTOMODE != 0
            && self
                .channels
                .iter()
                .any(|channel| channel.waiting || !channel.loads.is_empty() || channel.requesting);
        let since = self.in_stop.asks_bus.unwrap_or(cx.time());
        let told = InStop { asks_bus: asks.then_some(since), ..InStop::default() };
        gate::in_stop_tell(self.gate, &mut self.in_stop, told, cx);
    }

    // ---- the outputs ----

    /// Move the output of channel `which`. The next cycle at which it moves by
    /// itself.
    fn convert(&mut self, which: usize, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let now = cx.time();
        let is_calibrated = self.cr(which) & CEN != 0;
        let Some(since) = self.channels[which].enabled else {
            self.drive(which, Drive::HighZ, cx);
            if is_calibrated {
                self.supply_check(cx)?;
            }
            return Ok(None);
        };
        let ready = self.ready(which, since).chip;
        if now < ready {
            self.drive(which, Drive::Unknown, cx);
            return Ok(Some(cx.clock.edge_at_or_after(ready)));
        }
        let vdda = self.supply_check(cx)?;
        let vref = self.reference_check(vdda, cx)?;
        self.output_check(which, cx)?;
        let mcr = self.mcr(which);
        let to = self.target(which, vdda, vref);
        let (output, end) = if mcr & HOLDS != 0 {
            self.hold(which, to, vdda, cx)?
        } else {
            let settling = self.wiring().settling[usize::from(mcr & UNBUFFERED != 0)];
            let channel = &mut self.channels[which];
            let motion = channel.motion.get_or_insert(Motion::resting(to, now));
            if motion.to != to {
                *motion = motion.onwards(to, vref * 1e6, settling, now);
            }
            (Drive::Voltage(Voltage::from_uv(motion.output(now))), motion.end)
        };
        self.drive(which, output, cx);
        Ok((now < end).then(|| cx.clock.edge_at_or_after(end)))
    }

    /// The output of channel `which` in the sample and hold mode, on its way to
    /// `to` microvolts, and until when.
    fn hold(
        &mut self,
        which: usize,
        to: i64,
        vdda: f64,
        cx: &mut BusCx,
    ) -> Result<(Drive, Time), PeripheralFault> {
        let now = cx.time();
        let held = self.channels[which].motion.filter(|motion| motion.to == to);
        let motion = match held {
            Some(motion) => motion,
            None => {
                let charging = self.charging(which, vdda, cx)?;
                let hz = self.hold_hz(cx)?;
                let sample = u64::from(self.shsr[which] + 1) * 1_000_000_000_000 / hz;
                if Time::from_ps(sample) < charging.longest {
                    return undefined(
                        "a sample phase of the DAC (DAC_SHSRx) too short for its capacitor",
                    );
                }
                let motion = Motion::between(to, now, now + charging.chip);
                *self.channels[which].motion.insert(motion)
            }
        };
        let end = motion.end;
        let output = if now < end { Drive::Unknown } else { Drive::Voltage(Voltage::from_uv(to)) };
        Ok((output, end))
    }

    /// How long the capacitor of channel `which` takes to charge: table 345, or
    /// tSAMP for the one inside the chip.
    fn charging(&self, which: usize, vdda: f64, cx: &BusCx) -> Result<StartUp, PeripheralFault> {
        let wiring = self.wiring();
        let mode = self.mcr(which) & MODE;
        if mode == MODE {
            return Ok(wiring.sampling);
        }
        let net = wiring.outputs[which].net;
        let farads = cx.nets.elements_on(net).filter_map(|id| match cx.nets.element(id) {
            Element::Capacitor { ends, capacitance } if ends.contains(&wiring.gnd) => {
                Some(capacitance.as_af() as f64 / 1e18)
            }
            _ => None,
        });
        let farads: f64 = farads.sum();
        if farads == 0.0 {
            return undefined(
                "the DAC's sample and hold mode on a pin without a capacitor to ground",
            );
        }
        let is_unbuffered = usize::from(mode & UNBUFFERED != 0);
        let ohms = [RBON, RBOFF][is_unbuffered][usize::from(vdda < 2.7)];
        let seconds = SAMPLING[is_unbuffered] + 10.0 * ohms * farads;
        let time = Time::from_ps((seconds * 1e12) as u64);
        Ok(StartUp { chip: time, longest: time })
    }

    /// The frequency of the clock of the sample and hold mode, which has to
    /// run.
    fn hold_hz(&self, cx: &BusCx) -> Result<u64, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let source = kernels::DAC_HOLD.source(&shared.u5.counted.ccipr).expect("it has one bit");
        match kernels::counted(source, cx.time(), shared) {
            Some(clock) => Ok(clock.hz()),
            None => refused("the DAC's sample and hold mode with its clock (DAC1SEL) off"),
        }
    }

    /// What the output of channel `which` settles at with VDDA at `vdda` and
    /// VREF+ at `vref`, in microvolts.
    fn target(&self, which: usize, vdda: f64, vref: f64) -> i64 {
        let volts = microvolts(vref * f64::from(self.channels[which].data()) / 4096.0);
        if self.mcr(which) & UNBUFFERED != 0 {
            volts
        } else {
            volts.clamp(BUFFERED, microvolts(vdda) - BUFFERED)
        }
    }

    /// VDDA, which has to be there, in volts.
    fn supply_check(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let wiring = self.wiring();
        if cx.nets.level(wiring.asv) != Level::High {
            return undefined("the DAC on with VDDA isolated (ASV in PWR_SVMCR clear)");
        }
        match cx.nets.voltage(wiring.vdda, wiring.gnd) {
            Some(volts) if volts < LEAST_VDDA => undefined("the DAC on with VDDA below 1.6 V"),
            Some(volts) => Ok(volts),
            None => refused("the DAC with no voltage known for VDDA"),
        }
    }

    /// VREF+ with VDDA at `vdda`, in volts, which has to be there: table 115.
    fn reference_check(&self, vdda: f64, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let wiring = self.wiring();
        if wiring.vref == wiring.vdda {
            return Ok(vdda);
        }
        match cx.nets.voltage(wiring.vref, wiring.gnd) {
            Some(volts) if volts < LEAST_VREF - NEAR => {
                undefined("the DAC on with VREF+ below 1.6 V")
            }
            Some(volts) if volts > vdda + NEAR => undefined("the DAC on with VREF+ above VDDA"),
            Some(volts) => Ok(volts),
            None => refused("the DAC with no voltage known for VREF+"),
        }
    }

    /// What the output of channel `which` needs, once it is ready.
    fn output_check(&self, which: usize, cx: &BusCx) -> Result<(), PeripheralFault> {
        let mode = self.mcr(which) & MODE;
        if mode & UNBUFFERED == 0 && half(self.ccr, which) != TRIMS[which] {
            return refused("the buffer of a DAC channel with an OTRIMx that is not its trimming");
        }
        let (port, pin) = self.wiring().outputs[which].pad;
        let is_analog = cx.shared::<Shared>().inputs[&port].analog >> pin & 1 != 0;
        if mode & 0b11 != 0b11 && !is_analog {
            return undefined("an output of the DAC on a pin that is not in analog mode");
        }
        Ok(())
    }

    /// Drive the output of channel `which` where DAC_MCR has it: table 346.
    fn drive(&mut self, which: usize, output: Drive, cx: &mut BusCx) {
        // The driver of the pin, and whether the signal inside is driven.
        let (pin, inside) = match self.mcr(which) & MODE {
            0b000 => (Some(0), false),
            0b001 => (Some(0), true),
            0b010 => (Some(1), false),
            0b100 => (Some(2), false),
            0b101 => (Some(2), true),
            0b110 => (Some(3), true),
            _ => (None, true),
        };
        let wiring = self.wiring();
        let drivers = wiring.outputs[which].drivers;
        let driven = iter::zip(&mut self.channels[which].driven, drivers).enumerate();
        for (index, (driven, driver)) in driven {
            let is_selected = pin == Some(index) || index == 4 && inside;
            let drive = if is_selected { output } else { Drive::HighZ };
            if *driven != Some(drive) {
                *driven = Some(drive);
                cx.drive(driver, drive);
            }
        }
    }

    /// Have the crossings wake the function once VDDA or VREF+ is another.
    fn supply_watch(&mut self, cx: &mut BusCx) {
        let wiring = self.wiring();
        let gnd = wiring.gnd;
        for (which, net) in [wiring.vdda, wiring.vref].into_iter().enumerate() {
            let volts = self.is_on().then(|| cx.nets.voltage(net, gnd)).flatten().map(microvolts);
            if self.watched[which] == volts {
                continue;
            }
            self.watched[which] = volts;
            for (crossing, aside) in iter::zip(wiring.supply[which], [-10, 10]) {
                match volts {
                    Some(volts) => {
                        cx.crossing_aim(crossing, net, gnd, Voltage::from_uv(volts + aside));
                    }
                    // What never changes.
                    None => cx.crossing_aim(crossing, gnd, gnd, Voltage::from_volts(1)),
                }
            }
        }
    }

    // ---- the interrupt ----

    fn interrupts_now(&self) -> bool {
        // At the place of DMAUDRx.
        self.udr & self.cr != 0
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

    /// Have RCC keep the clocks that are in use, which have to run.
    fn users_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let holds = |which| self.cr(which) & EN != 0 && self.mcr(which) & HOLDS != 0;
        let is_triggered = |which| self.cr(which) & TEN != 0 && self.cr(which) & TSEL != 0;
        let shared = cx.shared::<Shared>();
        let mut users = Vec::new();
        if [0, 1].into_iter().any(holds) {
            self.hold_hz(cx)?;
            users.extend(kernels::DAC_HOLD.source(&shared.u5.counted.ccipr));
        }
        if [0, 1].into_iter().any(is_triggered) {
            users.push(AdcDac::source(shared));
        }
        if users != self.users {
            let counted = &mut cx.shared_mut::<Shared>().u5.counted;
            counted.user_remove(self.gate);
            users.iter().for_each(|&source| counted.user_add(self.gate, source));
            self.users = users;
        }
        Ok(())
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !both([CR_BITS; 2]) != 0 {
            return refused(RESERVED);
        }
        let mut after = [0, 1].map(|which| half(value, which));
        for (which, after) in after.iter_mut().enumerate() {
            let before = self.cr(which);
            if before & EN != 0 {
                // Section 35.7.1: "Otherwise, the write operation is ignored".
                *after = *after & !CEN | before & CEN;
                if (before ^ *after) & (TSEL | MAMP) != 0 && *after & EN != 0 {
                    return undefined("a change of TSELx or MAMPx in DAC_CR while ENx is set");
                }
            }
            self.cr_check(which, *after)?;
        }
        let before = [0, 1].map(|which| self.cr(which));
        self.cr = both(after);
        for (which, (before, after)) in iter::zip(before, after).enumerate() {
            self.channel_follow(which, before, after, cx)?;
        }
        self.users_follow(cx)?;
        let hold = if self.cr & both([TEN; 2]) != 0 {
            Hold::Unstoppable("stopping the clock of a DAC with a trigger enabled (TENx)")
        } else {
            Hold::Idle
        };
        gate::hold_tell(self.gate, hold, cx);
        Ok(())
    }

    /// Check `cr`, the bits that DAC_CR is to have for channel `which`.
    fn cr_check(&self, which: usize, cr: u32) -> Result<(), PeripheralFault> {
        let mcr = self.mcr(which);
        if cr & EN != 0 && cr & CEN != 0 {
            return undefined("ENx and CENx both set in DAC_CR");
        }
        if cr & CEN != 0 && mcr & UNBUFFERED != 0 {
            return undefined("the calibration of a DAC channel without its buffer");
        }
        if cr & (EN | CEN) != 0 && self.wiring.is_none() {
            return refused("the DAC on a chip without rails");
        }
        if cr & TEN == 0 {
            return Ok(());
        }
        let select = (cr & TSEL) >> 2;
        if select != 0 && !TRIGGERS.iter().any(|&(id, _)| id == select) {
            return refused("a reserved trigger of DAC_CR's TSELx");
        }
        if cr & WAVE == WAVE {
            return refused(RESERVED);
        }
        if cr & WAVE != 0 && mcr & (DMADOUBLE | SINFORMAT) != 0 {
            return refused("a wave of the DAC with DMADOUBLEx or SINFORMATx");
        }
        Ok(())
    }

    /// Follow a change of the bits of DAC_CR for channel `which`.
    fn channel_follow(
        &mut self,
        which: usize,
        before: u32,
        after: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let changed = before ^ after;
        if changed & (TEN | TSEL) != 0 {
            let select = (after & TSEL) >> 2;
            let selected = (after & TEN != 0 && select != 0).then_some((select, false));
            self.channels[which].triggers.select(selected, cx)?;
        }
        let is_holding = after & EN != 0 && self.mcr(which) & HOLDS != 0;
        let channel = &mut self.channels[which];
        if changed & EN != 0 {
            channel.enabled = (after & EN != 0).then(|| cx.time());
            channel.has_waited = false;
            channel.motion = None;
            if is_holding {
                self.write_start(which, cx)?;
            }
        }
        let channel = &mut self.channels[which];
        if changed & CEN != 0 {
            channel.trimmed_at = cx.time();
        }
        if after & DMAEN == 0 {
            channel.requesting = false;
        }
        if changed & WAVE != 0 {
            channel.wave = Wave::default();
        }
        // Section 35.4.6: DHR goes to DOR "if no hardware trigger is selected
        // (TENx bit in DAC_CR register is reset)". The channel may be busy with
        // a trigger still. One that goes off with two data keeps DOR.
        let is_double = self.mcr(which) & DMADOUBLE != 0;
        if before & !after & TEN != 0 && (after & EN != 0 || !is_double) {
            let free_at = self.latency(cx.time(), cx)?;
            let channel = &mut self.channels[which];
            let load_at = channel.free_at.max(cx.cycle + 1);
            channel.free_at = channel.free_at.max(free_at);
            channel.loads.push((load_at, By::Write));
        }
        Ok(())
    }

    /// TSAMPLEx goes to the clock of the sample and hold mode, for which BWSTx
    /// is set.
    fn write_start(&mut self, which: usize, cx: &BusCx) -> Result<(), PeripheralFault> {
        let time = Time::from_ps(WRITING * 1_000_000_000_000 / self.hold_hz(cx)?);
        self.channels[which].writing_until = cx.time() + time;
        Ok(())
    }

    fn mcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(both([MODE | DMADOUBLE | SINFORMAT; 2]) | HFSEL) != 0 || value & HFSEL == HFSEL
        {
            return refused(RESERVED);
        }
        let mut new = value;
        for which in [0, 1] {
            let cr = self.cr(which);
            let shift = 16 * which;
            let changes = half(value ^ self.mcr, which) & !HFSEL;
            if cr & (EN | CEN) != 0 {
                // Section 35.7.16: "If EN1 = 1 or CEN1 = 1 the write operation
                // is ignored".
                new = new & !(MODE << shift) | self.mcr & MODE << shift;
            }
            if changes & SINFORMAT != 0 && cr & EN != 0 {
                return undefined("a change of SINFORMATx in DAC_MCR while ENx is set");
            }
            if changes & DMADOUBLE != 0 {
                if cr & (EN | DMAEN) != 0 {
                    return undefined("a change of DMADOUBLEx in DAC_MCR with ENx or DMAENx set");
                }
                let channel = &mut self.channels[which];
                (channel.is_second, channel.has_second) = (false, false);
            }
        }
        if (value ^ self.mcr) & HFSEL != 0 && self.is_on() {
            return undefined("a change of HFSEL in DAC_MCR while ENx is set");
        }
        self.mcr = new;
        [0, 1].into_iter().try_for_each(|which| self.cr_check(which, self.cr(which)))?;
        self.users_follow(cx)
    }

    /// Take `data`, DHR and DHRB if they are written, as the data of channel
    /// `which`.
    fn dhr_write(
        &mut self,
        which: usize,
        [first, second]: [u16; 2],
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.free_check(which, cx.time(), cx)?;
        let is_double = self.mcr(which) & DMADOUBLE != 0;
        if second != 0 && !is_double {
            return refused("DACCxDHRB without DMADOUBLEx in DAC_MCR");
        }
        self.ready_check(which, cx);
        self.channels[which].dhr = [first, second];
        if self.cr(which) & TEN == 0 {
            self.start(which, cx.time(), By::Write, cx)?;
        }
        Ok(())
    }

    /// Write one of the registers of the data, if `offset` is that of one.
    fn data_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<bool, PeripheralFault> {
        let is_signed = |which| self.mcr(which) & SINFORMAT != 0;
        let split = |form: usize| [value & ((1 << SECOND[form]) - 1), value >> SECOND[form]];
        for (which, registers) in reg::DHR.iter().enumerate() {
            if let Some(form) = registers.iter().position(|&at| at == offset) {
                let [first, second] = split(form);
                let first = unaligned(first, form, is_signed(which))?;
                let second = unaligned(second, form, is_signed(which))?;
                self.dhr_write(which, [first, second], cx)?;
                return Ok(true);
            }
        }
        let Some(form) = reg::DHRD.iter().position(|&at| at == offset) else { return Ok(false) };
        if self.mcr & both([DMADOUBLE; 2]) != 0 {
            return refused("the DAC's dual registers with DMADOUBLEx in DAC_MCR");
        }
        let [first, second] = split(form);
        let data = [unaligned(first, form, is_signed(0))?, unaligned(second, form, is_signed(1))?];
        for (which, dhr) in data.into_iter().enumerate() {
            self.dhr_write(which, [dhr, 0], cx)?;
        }
        Ok(true)
    }

    fn swtrgr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !0b11 != 0 {
            return refused(RESERVED);
        }
        for which in (0..2).filter(|which| value >> which & 1 != 0) {
            if self.cr(which) & (TEN | TSEL) != TEN {
                return undefined("SWTRIGx without TENx and TSELx for it in DAC_CR");
            }
            self.start(which, cx.time(), By::Software, cx)?;
        }
        Ok(())
    }

    /// Take the fields of `value`, each `bits` of a half, for the channels that
    /// are off: sections 35.7.19 and 35.7.20 have the others ignored.
    fn while_off(&self, old: u32, value: u32, bits: u32) -> Result<u32, PeripheralFault> {
        if value & !both([bits; 2]) != 0 {
            return refused(RESERVED);
        }
        Ok(both(
            [0, 1].map(|which| {
                half(if self.cr(which) & (EN | CEN) != 0 { old } else { value }, which)
            }),
        ))
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.data_write(offset, value, cx)? {
            return Ok(());
        }
        if let Some(which) = reg::SHSR.iter().position(|&at| at == offset) {
            if value & !TIMES != 0 {
                return refused(RESERVED);
            }
            // Section 35.7.17: "If BWST1 = 1, the write operation is ignored".
            if cx.time() >= self.channels[which].writing_until {
                self.write_start(which, cx)?;
                self.shsr[which] = value;
            }
            return Ok(());
        }
        match offset {
            reg::CR => self.cr_write(value, cx)?,
            reg::SWTRGR => self.swtrgr_write(value, cx)?,
            // Only DMAUDRx can be written.
            reg::SR => self.udr &= !value,
            reg::CCR => {
                if value & !both([OTRIM; 2]) != 0 {
                    return refused(RESERVED);
                }
                for which in [0, 1] {
                    if half(self.ccr ^ value, which) != 0 {
                        self.channels[which].trimmed_at = cx.time();
                    }
                }
                self.ccr = value;
            }
            reg::MCR => self.mcr_write(value, cx)?,
            reg::SHHR => self.shhr = self.while_off(self.shhr, value, TIMES)?,
            reg::SHRR => self.shrr = self.while_off(self.shrr, value, REFRESH)?,
            reg::AUTOCR => {
                if value & !AUTOMODE != 0 {
                    return refused(RESERVED);
                }
                self.autocr = value;
            }
            // Read-only.
            offset if reg::DOR.contains(&offset) => {}
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// DAC_SR, of which reading DACxRDY is waiting for it.
    fn status(&mut self, cx: &BusCx) -> Result<u32, PeripheralFault> {
        let now = cx.time();
        let mut halves = [0; 2];
        for (which, value) in halves.iter_mut().enumerate() {
            let is_calibrated = self.cr(which) & CEN != 0;
            let ready = self.channels[which].enabled.map(|since| self.ready(which, since).chip);
            let trimming = self.wiring().trimming;
            let channel = &mut self.channels[which];
            if is_calibrated && now < channel.trimmed_at + trimming {
                return undefined("DAC_SR read within tTRIM of a write of OTRIMx or CENx");
            }
            if ready.is_some_and(|ready| now >= ready) {
                *value |= RDY;
                channel.has_waited = true;
            }
            if channel.is_second {
                *value |= DORSTAT;
            }
            if is_calibrated && half(self.ccr, which) >= TRIMS[which] {
                *value |= CAL_FLAG;
            }
            if now < channel.writing_until {
                *value |= BWST;
            }
        }
        Ok(both(halves) | self.udr)
    }

    /// The offset of the register that an access is to.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the DAC with its clock disabled in RCC_AHB3ENR");
        }
        if size != Size::Word {
            return refused("a byte or half-word access to a DAC register");
        }
        if self.wiring.is_none() {
            return refused("the DAC on a chip without rails");
        }
        Ok(addr - self.base)
    }
}

const TOO_SOON: &str =
    "an update of a DAC channel before the cycles that HFSEL asks for since the last";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        self.catch_up(cx)?;
        for (which, registers) in reg::DHR.iter().enumerate() {
            if let Some(form) = registers.iter().position(|&at| at == offset) {
                let [first, second] = self.channels[which].dhr.map(|dhr| aligned(dhr, form));
                return Ok(first | second << SECOND[form]);
            }
        }
        if let Some(form) = reg::DHRD.iter().position(|&at| at == offset) {
            let [first, second] =
                self.channels.each_ref().map(|channel| aligned(channel.dhr[0], form));
            return Ok(first | second << SECOND[form]);
        }
        if let Some(which) = reg::DOR.iter().position(|&at| at == offset) {
            return Ok(both(self.channels[which].dor.map(u32::from)));
        }
        if let Some(which) = reg::SHSR.iter().position(|&at| at == offset) {
            return Ok(self.shsr[which]);
        }
        match offset {
            reg::CR => Ok(self.cr),
            // Write-only.
            reg::SWTRGR => Ok(0),
            reg::SR => self.status(cx),
            reg::CCR => Ok(self.ccr),
            reg::MCR => Ok(self.mcr),
            reg::SHHR => Ok(self.shhr),
            reg::SHRR => Ok(self.shrr),
            reg::AUTOCR => Ok(self.autocr),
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

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        // Standby and Shutdown reset it.
        if mode.is_none() || shared.standby.is_some() {
            return Ok(false);
        }
        if shared.lpms > STOP_2 && self.is_on() {
            return refused(
                "Stop 3 mode with the DAC on, of which DS14216 rev 5 table 9 and RM0456 rev 7 \
                 table 100 disagree",
            );
        }
        let is_triggered = |which: &usize| self.cr(*which) & TEN != 0;
        if self.autocr & AUTOMODE == 0 || ![0, 1].iter().any(is_triggered) {
            return Ok(false);
        }
        if ![0, 1].iter().filter(|&it| is_triggered(it)).all(|&it| self.mcr(it) & HOLDS != 0) {
            return undefined("Stop mode with AUTOMODE and a DAC channel not in sample and hold");
        }
        if !matches!(AdcDac::source(shared), Source::Hsi16 | Source::Msik) {
            return undefined("Stop mode with AUTOMODE and a DAC not on the HSI16 or MSIK");
        }
        if shared.srdamr & autonomous("DAC1").expect("it is in the SmartRun domain") == 0 {
            return refused("Stop mode with AUTOMODE and DAC1AMEN of RCC_SRDAMR clear");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        shared.gates.in_stop_set(self.gate, InStop::default());
        shared.u5.counted.user_remove(self.gate);
        let channels = [0, 1].map(|which| {
            let Channel { driven, requested, acknowledged, .. } = self.channels[which].clone();
            Channel { driven, requested, acknowledged, ..initial.channels[which].clone() }
        });
        let watched = self.watched;
        self.clone_from(initial);
        (self.channels, self.watched) = (channels, watched);
        for channel in &mut self.channels {
            channel.triggers.select(None, cx)?;
        }
        self.catch_up(cx)?;
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests;
