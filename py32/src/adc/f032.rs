//! The PY32F032's ADC: PY32F032 Reference Manual (Chinese) V0.3 ("RM") chapter
//! 14.
//!
//! It is not the PY32F030's but one with regular and injected conversions, much
//! as the STM32G4's. The PY32F032 Datasheet V0.11 ("DS") has its limits, in
//! tables 5-26, 5-32 and 5-33.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function wakes for the next step of what the ADC does
//! and for its triggers.
//!
//! # Clock
//!
//! CKMODE of ADC_CCR selects PCLK, a half or a quarter of it, or the clock that
//! ADCSEL of RCC_CCIPR selects, divided by PRESC (section 14.3.6). RCC has a
//! model of SYSCLK alone there. What happens shows at the first edge of HCLK at
//! or after it. A clock of the ADC outside the range of DS table 5-26 for its
//! VCC is a finding: 4 MHz to 8, 16 or 48 MHz, or up to 2 MHz on VREFBUF.
// DS table 5-26 gives the most samples a second too, 3 million at 48 MHz. That
// is 16 cycles for each, and the shortest sampling of 2.5 cycles makes 15. The
// model does not report those.
//!
//! # Power
//!
//! ADEN enables the ADC, and ADRDY is set after tSTAB, 3 µs at most. A
//! conversion started before waits for that, and is a finding. ADCAL calibrates
//! with ADEN clear, in 192 cycles of the ADC's clock for each of the 1 to 32
//! times that CALNUM selects, and sets EOCAL, OFFSUC and CAPSUC. The model's
//! ADC has no offset, so a calibration changes nothing else, and the model does
//! not check that firmware calibrates. ADEN does nothing in the four cycles
//! after it.
// Puya's HAL, in ADC_Enable: "If ADEN bit is set less than 4 ADC clock cycles
// after the ADCAL bit has been cleared (after a calibration), ADEN bit is reset
// by the calibration logic."
// TODO: measure on hardware: the start-up time (the model: the longest of DS),
// and the time of a calibration with CALNUM above 0, which no document gives.
//!
//! # Conversions
//!
//! ADSTART converts the regular channels of ADC_SQR1 to ADC_SQR4 and JADSTART
//! the injected ones of ADC_JSQR, at once or at each edge of the trigger that
//! EXTSEL or JEXTSEL selects. The sampling begins 3, 2.75 or 2.625 cycles after
//! the start, with PCLK divided by 1, 2 or 4 (table 14-1), and takes the cycles
//! that ADC_SMPRx selects. The conversion follows, for half a cycle more than
//! the result has bits, and then the next of the sequence without a gap.
// TODO: measure on hardware: the delay with the clock of RCC, which is
// "uncertain" (the model: three cycles), and whether a start by software has
// the same as a trigger (the model: yes).
//!
//! An injected start resets the regular conversion under way, which begins
//! again after the injected ones (section 14.3.12.1). CONT, DISCEN, JDISCEN,
//! JAUTO and AUTDLY act as sections 14.3.10 to 14.3.12 and 14.3.22 have it.
// TODO: measure on hardware what a regular trigger does while an interrupted
// sequence waits for the injected one (the model: nothing).
//!
//! The result is the nearest code to 4095 × V / VCC, for the voltage as the
//! sampling ends. With fewer bits, RES, it is the upper ones of that. V is the
//! voltage of the pin's net, whatever the mode of its GPIO. A floating pin, or
//! one at a voltage that nobody knows, is a finding, and leaves the data
//! register without a defined value. VREFSEL puts VREFBUF in VCC's place (see
//! [`crate::vrefbuf`]).
//!
//! Channels 10 to 12 are the temperature sensor, VREFINT and a third of VCC,
//! and 13 and 14 the outputs of the operational amplifiers (see
//! [`crate::opa`]). TSEN and VREFINT_EN of ADC_CCR switch the first two on,
//! which the signals `<name>_TSEN` and `<name>_VREFEN` tell the comparators. A
//! sample of one of the five shorter than tsamp_setup, 20 µs, is a finding, and
//! so is a conversion within the longest that the sensor, VREFINT or VREFBUF
//! takes to start. The test gives the temperature, as
//! [`Config::temperature`](crate::Config::temperature). Production measures
//! the sensor and the references: see [`calibration`].
//!
//! A result that comes while EOC is set also sets OVR, and is lost, or with
//! OVRMOD replaces the one before. With DMAEN a regular result requests a read
//! of ADC_DR on the signal `<name>_DMA`, unless OVR is set. Without DMACFG, the
//! last item of the DMA's block ends the conversions, until firmware clears
//! DMAEN.
//!
//! # Watchdog
//!
//! AWD guards one channel or all of a group. A result outside the window of LT
//! and HT, compared as 12 bits, sets AWD, or with AWDFILT the last of several
//! in a row. The signal `<name>_AWD_OUT`, for the timers, goes high for a
//! result outside, and low for one of a guarded channel inside or with ADDIS.
// TODO: measure on hardware: how long after the end of a conversion the signal
// changes (the model: no time), and whether AWDFILT holds it back (the model:
// no).
//!
//! # Not modelled, and a fault
//!
//! - triggers but TRGO of TIM1 and TIM3: the "CC1" to "CC6" of the timers, of
//!   which no document says whether they are a match or an output, and EXTI's
//!   lines 11 and 15
//! - reading and writing calibration factors, RDVLD and WRVLD of ADC_CALFACT,
//!   whose values no document gives
//! - a regular trigger with AUTDLY during injected conversions, which section
//!   14.3.22.1 calls ignored and pending
//! - VCC below 1.7 V, and VREFBUF at or above VCC
//! - the ADC's clock faster than PCLK with the short samplings and the few bits
//!   that section 14.3.6 rules out
//! - PCLK as the ADC's clock with a prescaler, which leaves it without the duty
//!   cycle of 50 % that the same section asks for
//! - settings of a group written while its start bit is set, and ADC_CCR while
//!   the ADC is enabled or calibrates
//! - ADEN within four cycles of the ADC's clock after ADDIS (section 14.4.3)
//! - stopping the clock of the ADC in RCC while it is enabled or calibrates
//! - Stop mode during a conversion or a calibration

use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{DriverId, Level, NetId, Rails};
use microsim_core::sim::{Measured, Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_stm32::gate::{self, Gate, Hold};
use microsim_stm32::timer::trigger_output_of;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, Voltages,
};

use super::{
    BY, INTERNAL, JUNCTION, Sensor, code, drive, hasty, millivolts_in_bcd, refused, undefined,
};
use crate::opa::output_of;
use crate::{limits, vrefbuf};

/// Offsets of the registers: section 14.4.
pub mod reg {
    pub const ISR: u32 = 0x00;
    pub const IER: u32 = 0x04;
    pub const CR: u32 = 0x08;
    pub const CFGR: u32 = 0x0C;
    pub const CFGR2: u32 = 0x10;
    /// ADC_SMPR1 and ADC_SMPR2.
    pub const SMPR: [u32; 2] = [0x14, 0x18];
    pub const TR: u32 = 0x24;
    /// ADC_SQR1 to ADC_SQR4.
    pub const SQR: [u32; 4] = [0x30, 0x34, 0x38, 0x3C];
    pub const DR: u32 = 0x40;
    pub const JSQR: u32 = 0x4C;
    /// ADC_JDR1 to ADC_JDR4.
    pub const JDR: [u32; 4] = [0x80, 0x84, 0x88, 0x8C];
    pub const CALFACT: u32 = 0xB4;
    pub const CCR: u32 = 0x308;
}

// ADC_ISR and ADC_IER, sections 14.4.1 and 14.4.2.
pub const ADRDY: u32 = 1 << 0;
pub const EOSMP: u32 = 1 << 1;
pub const EOC: u32 = 1 << 2;
pub const EOS: u32 = 1 << 3;
pub const OVR: u32 = 1 << 4;
pub const JEOC: u32 = 1 << 5;
pub const JEOS: u32 = 1 << 6;
pub const AWD: u32 = 1 << 7;
pub const EOCAL: u32 = 1 << 11;
const REGULAR_FLAGS: u32 = EOSMP | EOC | EOS | OVR;
const INJECTED_FLAGS: u32 = JEOC | JEOS;
const FLAGS: u32 = ADRDY | REGULAR_FLAGS | INJECTED_FLAGS | AWD | EOCAL;

// ADC_CR, section 14.4.3.
pub const ADEN: u32 = 1 << 0;
pub const ADDIS: u32 = 1 << 1;
pub const ADSTART: u32 = 1 << 2;
pub const JADSTART: u32 = 1 << 3;
pub const ADSTP: u32 = 1 << 4;
pub const JADSTP: u32 = 1 << 5;
pub const RSTCAL: u32 = 1 << 27;
pub const ADCAL: u32 = 1 << 31;
/// The bits that are set by writing 1, and that writing 0 leaves.
const COMMANDS: u32 = ADEN | ADDIS | ADSTART | JADSTART | ADSTP | JADSTP | RSTCAL | ADCAL;

/// The number of its request in SYSCFG_CFGR3: RM table 11-1.
const DMA_REQUEST: u32 = 0;

// ADC_CFGR, section 14.4.4.
pub const DMAEN: u32 = 1 << 0;
pub const DMACFG: u32 = 1 << 1;
pub const RES: u32 = 0b11 << 3;
pub const EXTSEL: u32 = 0xF << 5;
pub const EXTEN: u32 = 0b11 << 10;
pub const OVRMOD: u32 = 1 << 12;
pub const CONT: u32 = 1 << 13;
pub const AUTDLY: u32 = 1 << 14;
pub const ALIGN: u32 = 1 << 15;
pub const DISCEN: u32 = 1 << 16;
pub const DISCNUM: u32 = 0b111 << 17;
pub const JDISCEN: u32 = 1 << 20;
pub const AWDSGL: u32 = 1 << 22;
pub const AWDEN: u32 = 1 << 23;
pub const JAWDEN: u32 = 1 << 24;
pub const JAUTO: u32 = 1 << 25;
pub const AWDCH: u32 = 0xF << 26;
const CFGR_BOTH: u32 = DMAEN | DMACFG | RES | AUTDLY | ALIGN | AWDSGL | JAUTO | AWDCH;
const CFGR_REGULAR: u32 = EXTSEL | EXTEN | OVRMOD | CONT | DISCEN | DISCNUM | AWDEN;
const CFGR_INJECTED: u32 = JDISCEN | JAWDEN;

/// `CALNUM` in ADC_CFGR2, section 14.4.5.
pub const CALNUM: u32 = 0b111 << 28;

// ADC_TR, section 14.4.8.
pub const LT: u32 = 0xFFF;
pub const AWDFILT: u32 = 0b111 << 12;
pub const HT: u32 = 0xFFF << 16;
const TR_RESET: u32 = HT;

/// The bits of ADC_SQR1 to ADC_SQR4, sections 14.4.9 to 14.4.12: fields of four
/// bits, six bits apart. The first of ADC_SQR1 is L.
const SQR_BITS: [u32; 4] = [0x0F3C_F3CF, 0x0F3C_F3CF, 0x0F3C_F3CF, 0x3CF];

// ADC_JSQR, section 14.4.14.
pub const JL: u32 = 0b11;
pub const JEXTSEL: u32 = 0xF << 2;
pub const JEXTEN: u32 = 0b11 << 6;

// ADC_CALFACT, section 14.4.16.
pub const OFFSUC: u32 = 1 << 20;
pub const CAPSUC: u32 = 1 << 21;

// ADC_CCR, section 14.4.17.
pub const CKMODE: u32 = 0b11 << 16;
pub const CKMODE_PCLK_2: u32 = 0b01 << 16;
pub const CKMODE_PCLK_4: u32 = 0b10 << 16;
pub const CKMODE_PCLK: u32 = 0b11 << 16;
pub const PRESC: u32 = 0xF << 18;
pub const VREFINT_EN: u32 = 1 << 22;
pub const TSEN: u32 = 1 << 23;
/// The current of the ADC's comparator, which changes nothing here.
pub const PWR_MODE: u32 = 0b111 << 25;
pub const VREFSEL: u32 = 1 << 28;
const CCR_BITS: u32 = CKMODE | PRESC | VREFINT_EN | TSEN | PWR_MODE | VREFSEL;
/// What PRESC divides by.
const DIVIDERS: [u64; 12] = [1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256];

/// The trigger EXTSEL and JEXTSEL 0 and 8, sections 14.4.4 and 14.4.14.
const TRIGGERS: [(u32, &str); 2] = [(0, "TIM1"), (8, "TIM3")];

/// The pins of channels 0 to 9: section 14.4.9.
const PINS: [(char, usize); 10] = [
    ('A', 0),
    ('A', 1),
    ('A', 2),
    ('A', 3),
    ('A', 4),
    ('A', 5),
    ('A', 6),
    ('A', 7),
    ('B', 0),
    ('B', 1),
];
// Those inside the chip.
const TEMPERATURE: usize = 10;
const VREFINT: usize = 11;
const SUPPLY: usize = 12;
const AMPLIFIERS: [usize; 2] = [13, 14];

/// Half cycles of the ADC's clock for which SMPx has a channel sampled: section
/// 14.4.6.
const SAMPLING: [u64; 8] = [5, 13, 25, 49, 95, 185, 495, 1281];
/// Those that a conversion then takes, by RES: section 14.3.17.
const CONVERTING: [u64; 4] = [25, 21, 17, 13];
/// Those of a calibration, tCAL, for each of the times of CALNUM: DS table
/// 5-26.
const CALIBRATION: u64 = 384;
/// Those after a calibration or ADDIS in which ADEN does not work.
const SETTLING: u64 = 8;
/// tSTAB, at most: DS table 5-26. Its typical value is 0.
const START_UP: Time = Time::from_us(3);

/// The factory's words with measurements of a typical chip. See
/// [`calibration`].
pub const FACTORY: [(u32, u32); 6] = [
    (VREFINT_CAL, 0x1200_0000),
    (VREFBUF_CAL[0], 0x1024_0000),
    (VREFBUF_CAL[1], 0x1500_0000),
    (VREFBUF_CAL[2], 0x2048_0000),
    (TS_CAL1, 943),
    (TS_CAL2, 1238),
];
const VREFINT_CAL: u32 = 0x1FFF_0F20;
const VREFBUF_CAL: [u32; 3] = [0x1FFF_0F28, 0x1FFF_0F2C, 0x1FFF_0F30];
const TS_CAL1: u32 = 0x1FFF_1120;
const TS_CAL2: u32 = 0x1FFF_1124;

/// What production measures of a chip with the parameters `voltages`, as the
/// words of [`FACTORY`] have it: RM table 4-4.
///
/// TS_CAL1 and TS_CAL2 are the ADC's results for the temperature sensor at 30
/// °C and 125 °C (section 14.3.24). Puya's LL driver has them measured with VCC
/// at 3.3 V. The others are VREFINT and VREFBUF at each voltage, for which no
/// document gives a format. The model takes the PY32F002B's: the millivolts as
/// four BCD digits in the upper half.
// TODO: check on hardware what those words have, and their lower halves, which
// are 0 here.
pub fn calibration(_: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    let sensor = Sensor::new(voltages);
    let result = |celsius| u32::from(code(sensor.volts(celsius), 3.3));
    let measured = |symbol| millivolts_in_bcd(voltages, symbol) << 16;
    let mut words = vec![(TS_CAL1, result(30.0)), (TS_CAL2, result(125.0))];
    words.push((VREFINT_CAL, measured("VREFINT")));
    let buffered = VREFBUF_CAL.into_iter().zip(vrefbuf::VOLTAGES);
    words.extend(buffered.map(|(address, symbol)| (address, measured(symbol))));
    words
}

/// The registers, with the reset values of section 14.4.
pub const REGISTERS: &[ModelledRegister] = &{
    const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
        ModelledRegister { name, offset, reset: Some(reset) }
    }
    [
        register("ISR", reg::ISR, 0),
        register("IER", reg::IER, 0),
        register("CR", reg::CR, 0),
        register("CFGR", reg::CFGR, 0),
        register("CFGR2", reg::CFGR2, 0),
        register("SMPR1", reg::SMPR[0], 0),
        register("SMPR2", reg::SMPR[1], 0),
        register("TR", reg::TR, TR_RESET),
        register("SQR1", reg::SQR[0], 0),
        register("SQR2", reg::SQR[1], 0),
        register("SQR3", reg::SQR[2], 0),
        register("SQR4", reg::SQR[3], 0),
        register("DR", reg::DR, 0),
        register("JSQR", reg::JSQR, 0),
        register("JDR1", reg::JDR[0], 0),
        register("JDR2", reg::JDR[1], 0),
        register("JDR3", reg::JDR[2], 0),
        register("JDR4", reg::JDR[3], 0),
        register("CALFACT", reg::CALFACT, 0),
        register("CCR", reg::CCR, 0),
    ]
};

const RESERVED: &str = "a reserved bit or value of an ADC register";
const STARTED: &str =
    "a change of the ADC's settings of a group while ADSTART or JADSTART is set (RM section 14.4)";
const ENABLED: &str = "a change of ADC_CCR while the ADC is enabled or calibrates";

/// The two groups of channels.
const REGULAR: usize = 0;
const INJECTED: usize = 1;

/// Add the ADC, with its DMA request `<name>_DMA`, the signal of its watchdog
/// `<name>_AWD_OUT`, and those for the comparators.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the ADC has one interrupt") };
    let volts = |symbol, cx: &Context| {
        cx.voltages.get(symbol).expect("the chip has the reference").as_volts()
    };
    let request_signal = format!("{name}_DMA");
    let outputs = [
        request_signal.clone(),
        format!("{name}_AWD_OUT"),
        format!("{name}_TSEN"),
        format!("{name}_VREFEN"),
    ]
    .map(|signal| {
        let net = cx.signal(&signal);
        cx.sim.driver_add(net, INTERNAL)
    });
    let wiring = Wiring {
        outputs,
        request_signal,
        triggers: TRIGGERS.map(|(select, timer)| (select, cx.signal(&trigger_output_of(timer)))),
        amplifiers: [0, 1].map(|which| cx.signal(&output_of("OPA", which))),
        vrefbuf: vrefbuf::SIGNALS.map(|signal| cx.signal(signal)),
        rails: cx.sim.rails(cx.sim.component()),
        vrefint: volts("VREFINT", cx),
        vrefbuf_volts: vrefbuf::VOLTAGES.map(|symbol| volts(symbol, cx)),
        sensor: Sensor::new(&cx.voltages),
        internal_sampling: limits::least(chip, "tsamp_int"),
        vrefint_start: limits::longest(chip, "tstart_VREFINT"),
        sensor_start: limits::longest(chip, "tSTART(TS)"),
        vrefbuf_start: limits::longest(chip, "tstart_VREFBUF"),
        temperature: cx.temperature.clone(),
    };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wiring: Arc::new(wiring),
        isr: 0,
        ier: 0,
        cfgr: 0,
        cfgr2: 0,
        smpr: [0; 2],
        tr: TR_RESET,
        sqr: [0; 4],
        jsqr: 0,
        calfact: 0,
        ccr: 0,
        since: [Time::ZERO; 2],
        vrefbuf: None,
        calibrated_at: None,
        settled_at: 0,
        disabled_until: 0,
        enabled: false,
        ready_at: None,
        triggers: [None; 2],
        groups: [Group::default(); 2],
        is_pending: false,
        job: None,
        unread: false,
        dr: Some(0),
        jdr: [Some(0); 4],
        injected_last: 0,
        outside: 0,
        is_outside: false,
        is_over: false,
        is_busy: false,
        driven: [None; 4],
        interrupted_before: false,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// What the ADC is connected to.
struct Wiring {
    /// The DMA request, the watchdog, and TSEN and VREFINT_EN.
    outputs: [DriverId; 4],
    request_signal: String,
    /// The nets of [`TRIGGERS`].
    triggers: [(u32, NetId); 2],
    amplifiers: [NetId; 2],
    /// [`vrefbuf::SIGNALS`].
    vrefbuf: [NetId; 3],
    rails: Option<Rails>,
    /// This chip's references, in volts: VREFINT, and VREFBUF by
    /// VREFBUF_OUT_SEL.
    vrefint: f64,
    vrefbuf_volts: [f64; 3],
    sensor: Sensor,
    /// tsamp_setup, the least sampling time of a channel inside the chip.
    internal_sampling: Time,
    /// The longest start-up times, which a conversion has to wait for.
    vrefint_start: Time,
    sensor_start: Time,
    vrefbuf_start: Time,
    /// The temperature of the die, in °C, if the test gives it.
    temperature: Option<Measured<f64>>,
}

/// Take the ADC through its steps, and start it on its triggers.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            regs.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let nets: Vec<_> = cx.regs(|regs| {
            let triggers = regs.triggers.iter().flatten().map(|trigger| trigger.net);
            triggers.chain(regs.wiring.vrefbuf).collect()
        });
        first(
            [cx.written()]
                .into_iter()
                .chain(wake.map(|cycle| cx.until(cycle)))
                .chain(nets.into_iter().map(|net| cx.changed(net))),
        )
        .await;
    }
}

/// The clock of the ADC, in ticks. A half cycle of it is `half` of them, and a
/// cycle of HCLK is `per`.
#[derive(Clone, Copy, Debug)]
struct Clock {
    half: u64,
    per: u64,
}

impl Clock {
    /// The first cycle of HCLK at or after `tick`.
    fn cycle(self, tick: u64) -> u64 {
        tick.div_ceil(self.per)
    }

    /// Its frequency with HCLK at `hclk`, in Hz.
    fn hz(self, hclk: u64) -> u64 {
        hclk * self.per / (2 * self.half)
    }
}

/// The signal that starts a group, and the edges of it that do.
#[derive(Clone, Copy, Debug)]
struct Trigger {
    net: NetId,
    level: Level,
    /// EXTEN or JEXTEN: rising edges, falling ones or both.
    edges: u32,
}

impl Trigger {
    /// Whether an edge that counts has come since the last call.
    fn take(&mut self, cx: &BusCx) -> bool {
        let before = std::mem::replace(&mut self.level, cx.nets.level(self.net));
        match (before, self.level) {
            (Level::Low, Level::High) => self.edges & 0b01 != 0,
            (Level::High, Level::Low) => self.edges & 0b10 != 0,
            _ => false,
        }
    }
}

/// A group of channels, and how far its sequence is.
#[derive(Clone, Copy, Debug, Default)]
struct Group {
    /// ADSTART or JADSTART.
    started: bool,
    /// The conversions left of those that a start or a trigger asked for.
    left: usize,
    /// The place in the sequence.
    position: usize,
    /// With AUTDLY, firmware has not taken the last results yet.
    waits: bool,
}

/// A conversion under way, by ticks of [`Clock`].
#[derive(Clone, Copy, Debug)]
struct Job {
    group: usize,
    channel: usize,
    sampled_at: u64,
    done_at: u64,
    /// The code, once it is sampled: None if the voltage is not known.
    code: Option<Option<u16>>,
}

/// The registers, and what the ADC does.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Arc<Wiring>,
    isr: u32,
    ier: u32,
    cfgr: u32,
    cfgr2: u32,
    smpr: [u32; 2],
    tr: u32,
    sqr: [u32; 4],
    jsqr: u32,
    /// OFFSUC and CAPSUC.
    calfact: u32,
    ccr: u32,
    /// When TSEN and VREFINT_EN were set, while they are.
    since: [Time; 2],
    /// VREFBUF_OUT_SEL, and since when VREFBUF has been on with it.
    vrefbuf: Option<(usize, Time)>,
    /// The cycle at which a calibration ends.
    calibrated_at: Option<u64>,
    /// The cycles from which ADEN works again after a calibration, and after
    /// ADDIS.
    settled_at: u64,
    disabled_until: u64,
    /// ADEN, and the time at which ADRDY is to be set.
    enabled: bool,
    ready_at: Option<Time>,
    /// Those of each group.
    triggers: [Option<Trigger>; 2],
    groups: [Group; 2],
    /// A regular start came during injected conversions.
    is_pending: bool,
    job: Option<Job>,
    /// ADC_DR has a result that was not read.
    unread: bool,
    /// The data registers, as far as they hold a defined value.
    dr: Option<u16>,
    jdr: [Option<u16>; 4],
    /// The place of the last injected result.
    injected_last: usize,
    /// How many results in a row were outside the watchdog's window, and
    /// whether the last was.
    outside: u32,
    is_outside: bool,
    /// The DMA has moved the last item of its block, in one-shot mode.
    is_over: bool,
    /// The clocks are held for a conversion or a calibration.
    is_busy: bool,
    /// The levels that the outputs of [`Wiring`] were last driven to.
    driven: [Option<bool>; 4],
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
}

impl Regs {
    fn has(&self, bits: u32) -> bool {
        self.cfgr & bits != 0
    }

    /// RES.
    fn res(&self) -> usize {
        ((self.cfgr & RES) >> 3) as usize
    }

    /// Whether a hardware trigger starts `group`, and not software.
    fn is_triggered(&self, group: usize) -> bool {
        if group == REGULAR { self.has(EXTEN) } else { self.jsqr & JEXTEN != 0 }
    }

    /// The half cycles of the ADC's clock that SMPx has `channel` sampled for.
    fn sampling(&self, channel: usize) -> u64 {
        SAMPLING[(self.smpr[channel / 10] >> (3 * (channel % 10)) & 0b111) as usize]
    }

    /// The channels of `group` in the order of their conversion.
    fn sequence(&self, group: usize) -> Vec<usize> {
        if group == INJECTED {
            let count = (self.jsqr & JL) as usize + 1;
            return (0..count)
                .map(|place| (self.jsqr >> (8 + 6 * place) & 0x3F) as usize)
                .collect();
        }
        // L is in the place of the first field of ADC_SQR1.
        let count = (self.sqr[0] & 0xF) as usize + 1;
        (1..=count).map(|place| (self.sqr[place / 5] >> (6 * (place % 5)) & 0xF) as usize).collect()
    }

    // ---- the clock ----

    fn clock(&self, cx: &BusCx) -> Clock {
        let shared = cx.shared::<Shared>();
        let apb = shared.clocks.apb_divider();
        match self.ccr & CKMODE {
            0 => {
                Clock { half: DIVIDERS[((self.ccr & PRESC) >> 18) as usize], per: 2 * shared.hpre }
            }
            CKMODE_PCLK_2 => Clock { half: 2 * apb, per: 2 },
            CKMODE_PCLK_4 => Clock { half: 4 * apb, per: 2 },
            _ => Clock { half: apb, per: 2 },
        }
    }

    /// The ticks from a start to the sampling: table 14-1.
    fn latency(&self, clock: Clock) -> u64 {
        match self.ccr & CKMODE {
            CKMODE_PCLK_2 => 11 * clock.half / 2,
            CKMODE_PCLK_4 => 21 * clock.half / 4,
            _ => 6 * clock.half,
        }
    }

    /// Report a clock outside its range for VCC, and refuse one that section
    /// 14.3.6 does not allow.
    fn clock_check(&self, cx: &mut BusCx) -> Result<Clock, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if self.ccr & CKMODE == CKMODE_PCLK && (shared.clocks.apb_divider(), shared.hpre) != (1, 1)
        {
            return undefined("PCLK as the ADC's clock with HPRE or PPRE of RCC_CFGR dividing");
        }
        let (clock, vcc) = (self.clock(cx), self.vcc(cx)?);
        let range = match vcc {
            _ if self.ccr & VREFSEL != 0 => 0..=2_000_000,
            ..1.7 => return undefined("the ADC with VCC below 1.7 V"),
            ..2.5 => 4_000_000..=8_000_000,
            ..2.7 => 4_000_000..=16_000_000,
            _ => 4_000_000..=48_000_000,
        };
        if !range.contains(&clock.hz(cx.shared::<Shared>().clocks.hclk())) {
            let (kind, time) = (FindingKind::ClockFrequency, cx.time());
            let by = "the ADC, whose clock is outside its range";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        Ok(clock)
    }

    /// Hold the clocks while the ADC counts them, and tell the gate what
    /// closing it does.
    fn clocks_hold(&mut self, cx: &mut BusCx) {
        let is_busy = self.job.is_some() || self.calibrated_at.is_some();
        if is_busy != self.is_busy {
            self.is_busy = is_busy;
            let shared = cx.shared_mut::<Shared>();
            shared.clocks.pclk_hold(is_busy);
            shared.clocks.sysclk_hold(is_busy);
        }
        let hold = if self.enabled || is_busy {
            Hold::Unstoppable("stopping the clock of the ADC while it is enabled or calibrates")
        } else {
            Hold::Idle
        };
        gate::hold_tell(self.gate, hold, cx);
    }

    // ---- what happens by itself ----

    /// Do what is due by the cycle being processed. The next cycle at which
    /// something is.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        self.vrefbuf_follow(cx);
        let result = self.noting(cx.cycle, |regs| {
            regs.steps_take(cx)?;
            regs.triggers_take(cx)
        });
        self.outputs_drive(cx);
        self.clocks_hold(cx);
        result?;
        let clock = self.clock(cx);
        let job = self.job.map(|job| if job.code.is_none() { job.sampled_at } else { job.done_at });
        let due = [
            self.calibrated_at,
            self.ready_at.map(|time| cx.clock.edge_at_or_after(time)),
            job.map(|tick| clock.cycle(tick)),
        ];
        Ok(due.into_iter().flatten().min().map(|cycle| cycle.max(cx.cycle + 1)))
    }

    /// See whether VREFBUF was switched on or off, or to another voltage.
    fn vrefbuf_follow(&mut self, cx: &BusCx) {
        let [on, low, high] =
            self.wiring.vrefbuf.map(|net| usize::from(cx.nets.level(net) == Level::High));
        let select = (on != 0).then_some(high << 1 | low);
        if select != self.vrefbuf.map(|(select, _)| select) {
            self.vrefbuf = select.map(|select| (select, cx.time()));
        }
    }

    /// Take the steps that are due.
    fn steps_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.calibrated_at.is_some_and(|cycle| cycle <= cx.cycle) {
            self.calibrated_at = None;
            self.calfact |= OFFSUC | CAPSUC;
            self.isr |= EOCAL;
            let clock = self.clock(cx);
            self.settled_at = cx.cycle + clock.cycle(SETTLING * clock.half);
        }
        if self.ready_at.is_some_and(|time| time <= cx.time()) {
            self.ready_at = None;
            self.isr |= ADRDY;
        }
        while let Some(mut job) = self.job {
            let next = if job.code.is_none() { job.sampled_at } else { job.done_at };
            if self.clock(cx).cycle(next) > cx.cycle {
                break;
            }
            // One that faults is over, or its step stays due for ever.
            self.job = None;
            if let Some(code) = job.code {
                self.converted(job, code, cx)?;
            } else {
                job.code = Some(self.sample(job.channel, cx)?);
                if job.group == REGULAR {
                    self.isr |= EOSMP;
                }
                self.job = Some(job);
            }
        }
        Ok(())
    }

    /// Take the triggers up to now. The injected group goes first.
    fn triggers_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        for group in [INJECTED, REGULAR] {
            let trigger = self.triggers[group].as_mut();
            if !trigger.is_some_and(|trigger| trigger.take(cx)) {
                continue;
            }
            if group == REGULAR {
                self.regular_trigger(cx)?;
            } else if self.groups[INJECTED].left == 0 && !self.groups[INJECTED].waits {
                self.start(INJECTED, cx)?;
            }
        }
        Ok(())
    }

    /// A regular trigger. One during the group's own conversions, or the delay
    /// after them, does nothing (sections 14.3.16 and 14.3.22.1).
    fn regular_trigger(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let [regular, injected] = self.groups;
        if injected.left > 0 && self.has(AUTDLY) && !self.has(JAUTO) {
            return refused(
                "a regular trigger of the ADC with AUTDLY during injected conversions, which \
                 section 14.3.22.1 calls ignored and pending",
            );
        }
        if self.is_over || regular.left > 0 || regular.waits || injected.waits {
            return Ok(());
        }
        if injected.left == 0 {
            return self.start(REGULAR, cx);
        }
        // Section 14.3.12.1: "the regular sequence is executed at the end of
        // the injected sequence". With JAUTO they are one.
        self.is_pending = !self.has(JAUTO);
        Ok(())
    }

    // ---- starts ----

    /// How many conversions a start of `group` asks for.
    fn length(&self, group: usize) -> usize {
        let left = self.sequence(group).len() - self.groups[group].position;
        match group {
            INJECTED if self.has(JDISCEN) => 1,
            REGULAR if self.has(DISCEN) => left.min(((self.cfgr & DISCNUM) >> 17) as usize + 1),
            _ => left,
        }
    }

    /// Start converting `group`, for a trigger or for its start bit.
    fn start(&mut self, group: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let clock = self.start_check(group, cx)?;
        self.groups[group].left = self.length(group);
        let mut from = cx.cycle;
        if let Some(ready) = self.ready_at {
            cx.report(Finding::busy(cx.time(), "the ADC, before ADRDY is set"));
            from = cx.clock.edge_at_or_after(ready);
        }
        self.begin(group, from * clock.per + self.latency(clock), clock)
    }

    /// Check what a start of `group` needs.
    fn start_check(&self, group: usize, cx: &mut BusCx) -> Result<Clock, PeripheralFault> {
        let sequence = self.sequence(group);
        sequence.iter().try_for_each(|&channel| self.channel_check(channel))?;
        if sequence.len() > 1 && self.tr & AWDFILT != 0 && self.has([AWDEN, JAWDEN][group]) {
            return undefined("AWDFILT in ADC_TR with several channels (RM section 14.3.23.1)");
        }
        let clock = self.clock_check(cx)?;
        // How many times PCLK the ADC's clock is, by half: section 14.3.6.
        let apb = cx.shared::<Shared>().clocks.apb_divider();
        let is_from = |times: u64| clock.per * apb >= 2 * times * clock.half;
        let is_short = || sequence.iter().any(|&channel| self.sampling(channel) <= SAMPLING[1]);
        // The note on RES in section 14.4.4 rules 6 bits out from PCLK itself
        // on, and section 14.3.6 only above it.
        let is_bad = is_from(4)
            || is_from(3) && self.res() > 0
            || is_from(2) && (self.res() > 1 || is_short())
            || is_from(1) && self.res() > 2;
        if is_bad {
            return undefined(
                "the ADC's clock too fast against PCLK for the sampling time or the resolution \
                 (RM section 14.3.6)",
            );
        }
        Ok(clock)
    }

    /// Refuse a channel that the chip lacks or that is off.
    fn channel_check(&self, channel: usize) -> Result<(), PeripheralFault> {
        match channel {
            TEMPERATURE if self.ccr & TSEN == 0 => {
                undefined("a conversion of the temperature sensor with TSEN in ADC_CCR clear")
            }
            VREFINT if self.ccr & VREFINT_EN == 0 => {
                undefined("a conversion of VREFINT with VREFINT_EN in ADC_CCR clear")
            }
            0..=14 => Ok(()),
            _ => refused("a reserved channel of the ADC"),
        }
    }

    // ---- conversions ----

    /// Begin sampling the channel of `group` that is next, at `tick`.
    fn begin(&mut self, group: usize, tick: u64, clock: Clock) -> Result<(), PeripheralFault> {
        let Some(&channel) = self.sequence(group).get(self.groups[group].position) else {
            return undefined("a sequence of the ADC that was made shorter than where it is");
        };
        let sampled_at = tick + self.sampling(channel) * clock.half;
        let done_at = sampled_at + CONVERTING[self.res()] * clock.half;
        self.job = Some(Job { group, channel, sampled_at, done_at, code: None });
        Ok(())
    }

    /// Go on with what waits for the ADC, at `tick`.
    fn proceed(&mut self, tick: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.job.is_some() {
            return Ok(());
        }
        let clock = self.clock(cx);
        let [regular, injected] = self.groups;
        if injected.left > 0 {
            return self.begin(INJECTED, tick, clock);
        }
        if regular.left > 0 {
            // Section 14.3.22.1: with JAUTO, "a new regular conversion can only
            // start at the end of the automatic delay of the injected sequence
            // before".
            let waits = regular.waits || self.has(JAUTO) && injected.waits;
            return if waits { Ok(()) } else { self.begin(REGULAR, tick, clock) };
        }
        if std::mem::take(&mut self.is_pending) {
            self.start_check(REGULAR, cx)?;
            self.groups[REGULAR].left = self.length(REGULAR);
            return self.begin(REGULAR, tick, clock);
        }
        Ok(())
    }

    /// The conversion of `job` ends, with `code` if it is known.
    fn converted(
        &mut self,
        job: Job,
        code: Option<u16>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.watch(job, code, cx)?;
        let data = code.map(|code| self.aligned(code));
        let Group { position, .. } = self.groups[job.group];
        let is_last = position + 1 == self.sequence(job.group).len();
        if job.group == REGULAR {
            self.store(data);
        } else {
            self.jdr[position] = data;
            self.injected_last = position;
            self.isr |= JEOC;
        }
        self.advance(job.group, is_last);
        self.proceed(job.done_at, cx)
    }

    /// The result of `code`, whose 12 bits RES cuts, as ALIGN has it in the
    /// data register: section 14.3.21.1.
    fn aligned(&self, code: u16) -> u16 {
        let res = self.res();
        let value = code >> (2 * res);
        if !self.has(ALIGN) {
            return value;
        }
        // 6 bits are "aligned on a byte".
        value << [4, 6, 8, 2][res]
    }

    /// Put a regular result into ADC_DR: section 14.3.21.2.
    fn store(&mut self, data: Option<u16>) {
        if self.isr & EOC != 0 {
            self.isr |= OVR;
        }
        if self.isr & OVR != 0 && !self.has(OVRMOD) {
            return;
        }
        self.dr = data;
        self.unread = true;
        self.isr |= EOC;
    }

    /// A conversion of group `which` is over, which `is_last` of its sequence.
    fn advance(&mut self, which: usize, is_last: bool) {
        let is_delayed = self.has(AUTDLY);
        let is_triggered = self.is_triggered(which);
        let group = &mut self.groups[which];
        group.left -= 1;
        group.position = if is_last { 0 } else { group.position + 1 };
        // Section 14.3.22.1: the delay comes "after each regular conversion …
        // and each sequence of injected conversions".
        group.waits = is_delayed && (which == REGULAR || is_last);
        let is_over = group.left == 0;
        if is_last {
            self.isr |= [EOS, JEOS][which];
        }
        if !is_over {
            return;
        }
        if which == REGULAR && self.has(JAUTO) {
            self.groups[INJECTED].left = self.sequence(INJECTED).len();
        }
        if which == REGULAR && self.has(CONT) {
            self.groups[REGULAR].left = self.sequence(REGULAR).len();
        } else if !is_triggered {
            self.groups[which].started = false;
        }
    }

    /// Compare `code` with the window, if the watchdog guards the channel of
    /// `job`: section 14.3.23.
    fn watch(
        &mut self,
        job: Job,
        code: Option<u16>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let single = (self.cfgr & AWDCH) >> 26;
        if !self.has([AWDEN, JAWDEN][job.group])
            || self.has(AWDSGL) && single as usize != job.channel
        {
            return Ok(());
        }
        // Table 14-2. A reset sets the bits of HT, which then is above every
        // result.
        let unused = (1 << (2 * self.res())) - 1;
        let (low, high) = (self.tr & LT, (self.tr & HT) >> 16);
        if low & unused != 0 || high & unused != 0 && high != 0xFFF {
            return undefined("a threshold in ADC_TR with bits below the resolution (table 14-2)");
        }
        let Some(code) = code else {
            let by = "the ADC's watchdog after a conversion of an unknown voltage";
            cx.report(Finding::undefined_register(cx.time(), by));
            return Ok(());
        };
        self.is_outside = !(low..=high).contains(&(u32::from(code) & !unused));
        self.outside = if self.is_outside { self.outside + 1 } else { 0 };
        if self.outside > (self.tr & AWDFILT) >> 12 {
            self.isr |= AWD;
        }
        Ok(())
    }

    /// The results of `group` are taken: a conversion that waited for that with
    /// AUTDLY starts.
    fn taken(&mut self, group: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if std::mem::take(&mut self.groups[group].waits) {
            let clock = self.clock(cx);
            self.proceed(cx.cycle * clock.per, cx)?;
        }
        Ok(())
    }

    /// End the conversions of `group`, and start its sequence over.
    fn stop(&mut self, group: usize) {
        self.groups[group] = Group::default();
        self.triggers[group] = None;
        self.job = self.job.filter(|job| job.group != group);
        if group == REGULAR {
            self.is_pending = false;
            if self.has(JAUTO) {
                self.stop(INJECTED);
            }
        }
    }

    // ---- voltages ----

    /// VCC, which a source holds.
    fn vcc(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(rails.vcc, rails.gnd));
        volts.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for VCC" })
    }

    /// The voltage of the full scale, with VCC at `vcc`: VREFBUF by VREFSEL.
    fn full_scale(&self, vcc: f64, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        if self.ccr & VREFSEL == 0 {
            return Ok(vcc);
        }
        let Some((select, since)) = self.vrefbuf else {
            return undefined("an ADC conversion on VREFBUF with VREFBUF_EN clear");
        };
        let volts = self.wiring.vrefbuf_volts[select];
        if volts >= vcc {
            return undefined("an ADC conversion on VREFBUF with VCC no higher than it");
        }
        if cx.time() < since + self.wiring.vrefbuf_start {
            hasty("an ADC conversion within tstart_VREFBUF of VREFBUF's start", cx);
        }
        Ok(volts)
    }

    /// The voltage of a net against GND, if it is known.
    fn outside_volts(&self, net: NetId, cx: &mut BusCx) -> Option<f64> {
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(net, rails.gnd));
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// The voltage of the temperature sensor.
    fn sensor(&self, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let temperature = self.wiring.temperature.as_ref();
        let Some(celsius) = temperature.and_then(|given| cx.measure(given, cx.time())) else {
            return refused(
                "the ADC's temperature sensor without a temperature for it to measure \
                 (Config::temperature, or the Die of a part built by name)",
            );
        };
        if !JUNCTION.contains(&celsius) {
            return undefined("the ADC's temperature sensor outside -40 to 110 degrees C");
        }
        if cx.time() < self.since[0] + self.wiring.sensor_start {
            hasty("an ADC conversion of the temperature sensor within tSTART(TS) of TSEN", cx);
        }
        Ok(self.wiring.sensor.volts(celsius))
    }

    /// Sample `channel` as its sampling ends. The code of 12 bits, if the
    /// voltage is known.
    fn sample(&self, channel: usize, cx: &mut BusCx) -> Result<Option<u16>, PeripheralFault> {
        let vcc = self.vcc(cx)?;
        let hz = self.clock(cx).hz(cx.shared::<Shared>().clocks.hclk());
        let lasting = Time::from_ps(self.sampling(channel) * 500_000_000_000 / hz);
        if channel >= TEMPERATURE && lasting < self.wiring.internal_sampling {
            hasty("an ADC sample of an internal channel shorter than tsamp_setup", cx);
        }
        let volts = match channel {
            TEMPERATURE => Some(self.sensor(cx)?),
            VREFINT => {
                if cx.time() < self.since[1] + self.wiring.vrefint_start {
                    hasty("an ADC conversion of VREFINT within tstart_VREFINT of VREFINT_EN", cx);
                }
                Some(self.wiring.vrefint)
            }
            SUPPLY => Some(vcc / 3.0),
            _ => {
                let amplifier = AMPLIFIERS.iter().position(|&amplifier| amplifier == channel);
                let net = amplifier.map(|which| self.wiring.amplifiers[which]);
                let net = net.unwrap_or_else(|| {
                    let (port, pin) = PINS[channel];
                    cx.shared::<Shared>().inputs[&port].pads[pin].net
                });
                self.outside_volts(net, cx)
            }
        };
        let full = self.full_scale(vcc, cx)?;
        Ok(volts.map(|volts| code(volts, full)))
    }

    // ---- the interrupt and the outputs ----

    fn interrupts_now(&self) -> bool {
        self.isr & self.ier != 0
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

    /// Whether the DMA is to read the results.
    fn is_for_dma(&self) -> bool {
        self.has(DMAEN) && !self.is_over
    }

    /// Drive the outputs of [`Wiring`] that changed.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        let levels = [
            self.is_for_dma() && self.unread && self.isr & OVR == 0,
            self.is_outside,
            self.ccr & TSEN != 0,
            self.ccr & VREFINT_EN != 0,
        ];
        for (which, level) in levels.into_iter().enumerate() {
            if self.driven[which] != Some(level) {
                self.driven[which] = Some(level);
                cx.drive(self.wiring.outputs[which], drive(level));
            }
        }
    }

    // ---- registers ----

    fn cr(&self) -> u32 {
        let bit = |set, bit| if set { bit } else { 0 };
        bit(self.enabled, ADEN)
            | bit(self.groups[REGULAR].started, ADSTART)
            | bit(self.groups[INJECTED].started, JADSTART)
            | bit(self.calibrated_at.is_some(), ADCAL)
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !COMMANDS != 0 {
            return refused(RESERVED);
        }
        let commands = value & !self.cr();
        let is_pair = [ADSTART | JADSTART, ADSTP | JADSTP].contains(&commands);
        if commands.count_ones() > 1 && !is_pair {
            return undefined("several commands in one write of ADC_CR");
        }
        match commands {
            0 => Ok(()),
            RSTCAL => {
                if self.job.is_some() || self.calibrated_at.is_some() {
                    return refused("RSTCAL in ADC_CR during a conversion or a calibration");
                }
                self.calfact = 0;
                Ok(())
            }
            ADCAL => self.calibrate(cx),
            ADEN => self.enable(cx),
            ADDIS => self.disable(cx),
            _ if commands & (ADSTART | JADSTART) != 0 => {
                for group in [INJECTED, REGULAR] {
                    if commands & [ADSTART, JADSTART][group] != 0 {
                        self.go(group, cx)?;
                    }
                }
                Ok(())
            }
            _ => self.stop_command(commands, cx),
        }
    }

    /// ADCAL: section 14.3.2.
    fn calibrate(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.enabled {
            return undefined("ADCAL in ADC_CR with ADEN set");
        }
        let clock = self.clock_check(cx)?;
        let times = 1 << ((self.cfgr2 & CALNUM) >> 28);
        self.calfact = 0;
        self.calibrated_at = Some(cx.cycle + clock.cycle(times * CALIBRATION * clock.half));
        Ok(())
    }

    /// ADEN: section 14.3.4.
    fn enable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.calibrated_at.is_some() {
            return undefined("ADEN in ADC_CR during a calibration");
        }
        if cx.cycle < self.disabled_until {
            return undefined(
                "ADEN in ADC_CR within four cycles of the ADC's clock after ADDIS (RM section \
                 14.4.3)",
            );
        }
        self.clock_check(cx)?;
        if cx.cycle >= self.settled_at {
            self.enabled = true;
            self.ready_at = Some(cx.time() + START_UP);
        }
        Ok(())
    }

    /// ADDIS.
    fn disable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled || self.groups.iter().any(|group| group.started) {
            return undefined("ADDIS in ADC_CR with ADEN clear or a start bit set");
        }
        self.stop(REGULAR);
        self.stop(INJECTED);
        (self.enabled, self.ready_at) = (false, None);
        self.is_outside = false;
        let clock = self.clock(cx);
        self.disabled_until = cx.cycle + clock.cycle(SETTLING * clock.half);
        Ok(())
    }

    /// ADSTART or JADSTART: section 14.3.13.
    fn go(&mut self, group: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled {
            return undefined("ADSTART or JADSTART in ADC_CR with ADEN clear");
        }
        if self.has(JAUTO) && (self.has(DISCEN | JDISCEN) || self.jsqr & JEXTEN != 0) {
            return undefined("JAUTO in ADC_CFGR with DISCEN, JDISCEN or JEXTEN set");
        }
        if self.has(JAUTO) && group == INJECTED {
            return undefined("JADSTART in ADC_CR with JAUTO set");
        }
        if self.has(DISCEN) && self.has(CONT | JDISCEN) {
            return undefined("DISCEN in ADC_CFGR together with CONT or JDISCEN");
        }
        if self.is_triggered(group) {
            self.trigger_select(group, cx)?;
            self.groups[group].started = true;
            return Ok(());
        }
        if self.groups[group].waits || self.has(JAUTO) && self.groups[INJECTED].waits {
            // Section 14.3.22.1: with the results not taken, "the hardware
            // makes sure that ADSTART and JADSTART cannot be set".
            return Ok(());
        }
        self.groups[group].started = true;
        if group == INJECTED {
            // Section 14.3.12.1: "the current conversion is reset", as another
            // takes its place.
            return self.start(INJECTED, cx);
        }
        if self.is_over {
            return refused(
                "a start of the ADC by software after the DMA's last item in one-shot mode, with \
                 DMAEN still set",
            );
        }
        if self.isr & EOC != 0 {
            // Section 14.3.13: "ADSTART should not be set if EOC is still
            // high."
            cx.report(Finding::busy(cx.time(), "the ADC, started by software while EOC is set"));
        }
        if self.groups[INJECTED].left > 0 {
            self.is_pending = true;
            return Ok(());
        }
        self.start(REGULAR, cx)
    }

    /// Watch the trigger that EXTSEL or JEXTSEL selects for `group`.
    fn trigger_select(&mut self, group: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let [edges, select] = if group == REGULAR {
            [(self.cfgr & EXTEN) >> 10, (self.cfgr & EXTSEL) >> 5]
        } else {
            [(self.jsqr & JEXTEN) >> 6, (self.jsqr & JEXTSEL) >> 2]
        };
        let known = self.wiring.triggers.iter().find(|&&(known, _)| known == select);
        let Some(&(_, net)) = known else {
            return match select {
                0..=7 => refused("a timer's channel as the ADC's trigger (EXTSEL or JEXTSEL)"),
                9 | 10 => refused("EXTI's line 11 or 15 as the ADC's trigger (EXTSEL or JEXTSEL)"),
                _ => refused(RESERVED),
            };
        };
        self.triggers[group] = Some(Trigger { net, level: cx.nets.level(net), edges });
        Ok(())
    }

    /// ADSTP, JADSTP or both: section 14.3.15.
    fn stop_command(&mut self, commands: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let stops = [commands & ADSTP != 0, commands & JADSTP != 0];
        for (stops, group) in stops.into_iter().zip(self.groups) {
            if stops && !group.started {
                return undefined("ADSTP or JADSTP in ADC_CR with its start bit clear");
            }
        }
        for group in [REGULAR, INJECTED] {
            if stops[group] {
                self.stop(group);
            }
        }
        let clock = self.clock(cx);
        self.proceed(cx.cycle * clock.per, cx)
    }

    /// Check a change of settings from `old` to `new`, whose bits `regular` do
    /// not change with ADSTART set, nor its bits `injected` with JADSTART.
    fn change_check(
        &self,
        [old, new]: [u32; 2],
        [regular, injected]: [u32; 2],
    ) -> Result<(), PeripheralFault> {
        let changed = old ^ new;
        let is_locked = |bits, group: usize| changed & bits != 0 && self.groups[group].started;
        if is_locked(regular, REGULAR) || is_locked(injected, INJECTED) {
            return undefined(STARTED);
        }
        Ok(())
    }

    /// The registers that hold settings, with their bits and those that ADSTART
    /// and JADSTART lock.
    ///
    /// Section 14.3.5 has ADC_TR and ADC_JSQR change at any time, and the notes
    /// of sections 14.4.8 and 14.4.14 only with the start bits clear.
    fn setting(&mut self, offset: u32) -> Option<(&mut u32, u32, [u32; 2])> {
        const BOTH: [u32; 2] = [u32::MAX; 2];
        if let Some(which) = reg::SMPR.iter().position(|&at| at == offset) {
            return Some((&mut self.smpr[which], [0x3FFF_FFFF, 0x7FFF][which], BOTH));
        }
        if let Some(which) = reg::SQR.iter().position(|&at| at == offset) {
            return Some((&mut self.sqr[which], SQR_BITS[which], [u32::MAX, 0]));
        }
        match offset {
            reg::IER => {
                let locked = [ADRDY | AWD | REGULAR_FLAGS, ADRDY | AWD | INJECTED_FLAGS];
                Some((&mut self.ier, FLAGS, locked))
            }
            reg::CFGR => {
                let locked = [CFGR_BOTH | CFGR_REGULAR, CFGR_BOTH | CFGR_INJECTED];
                Some((&mut self.cfgr, CFGR_BOTH | CFGR_REGULAR | CFGR_INJECTED, locked))
            }
            reg::TR => Some((&mut self.tr, LT | AWDFILT | HT, BOTH)),
            reg::JSQR => Some((&mut self.jsqr, u32::MAX, [0, u32::MAX])),
            _ => None,
        }
    }

    fn setting_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let (&mut old, bits, locked) = self.setting(offset).expect("it is one");
        if value & !bits != 0 {
            return refused(RESERVED);
        }
        self.change_check([old, value], locked)?;
        *self.setting(offset).expect("it is one").0 = value;
        match offset {
            // Another sequence begins with its first channel.
            offset if reg::SQR.contains(&offset) => self.groups[REGULAR].position = 0,
            reg::JSQR => self.groups[INJECTED].position = 0,
            reg::CFGR => {
                self.is_over &= value & DMAEN != 0;
                let changed = old ^ value;
                for (group, bits) in [(REGULAR, DISCEN | DISCNUM), (INJECTED, JDISCEN)] {
                    if changed & bits != 0 {
                        self.groups[group].position = 0;
                    }
                }
            }
            reg::TR => self.outside = 0,
            _ => {}
        }
        Ok(())
    }

    fn ccr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CCR_BITS != 0 || (value & PRESC) >> 18 >= DIVIDERS.len() as u32 {
            return refused(RESERVED);
        }
        if value != self.ccr && (self.enabled || self.calibrated_at.is_some()) {
            return undefined(ENABLED);
        }
        for (since, bit) in self.since.iter_mut().zip([TSEN, VREFINT_EN]) {
            if value & !self.ccr & bit != 0 {
                *since = cx.time();
            }
        }
        self.ccr = value;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.setting(offset).is_some() {
            return self.setting_write(offset, value);
        }
        match offset {
            reg::ISR => {
                let cleared = self.isr & value;
                self.isr &= !value;
                if cleared & EOC != 0 {
                    self.taken(REGULAR, cx)?;
                }
                if cleared & JEOS != 0 {
                    self.taken(INJECTED, cx)?;
                }
            }
            reg::CR => self.cr_write(value, cx)?,
            reg::CFGR2 => {
                if value & !CALNUM != 0 || (value & CALNUM) >> 28 > 5 {
                    return refused(RESERVED);
                }
                if value != self.cfgr2 && self.calibrated_at.is_some() {
                    return undefined("a change of CALNUM in ADC_CFGR2 during a calibration");
                }
                self.cfgr2 = value;
            }
            reg::CALFACT => {
                if value & !(OFFSUC | CAPSUC) != 0 {
                    return refused("the ADC's calibration factors (RDVLD, WRVLD in ADC_CALFACT)");
                }
                self.calfact &= !value;
            }
            reg::CCR => self.ccr_write(value, cx)?,
            // Read-only.
            offset if offset == reg::DR || reg::JDR.contains(&offset) => {}
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some((value, ..)) = self.setting(offset) {
            return Ok(*value);
        }
        if let Some(which) = reg::JDR.iter().position(|&at| at == offset) {
            // Section 14.3.18: it is cleared "by reading the corresponding
            // ADC_JDRy".
            if which == self.injected_last {
                self.isr &= !JEOC;
            }
            return Ok(defined(self.jdr[which], cx));
        }
        Ok(match offset {
            reg::ISR => self.isr,
            reg::CR => self.cr(),
            reg::CFGR2 => self.cfgr2,
            reg::DR => {
                self.dma_end_check(cx);
                self.unread = false;
                self.isr &= !EOC;
                let data = defined(self.dr, cx);
                self.taken(REGULAR, cx)?;
                data
            }
            reg::CALFACT => self.calfact,
            reg::CCR => self.ccr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// End the conversions if the read of ADC_DR under way is the DMA's last,
    /// in one-shot mode: section 14.3.21.5. The start bits stay set.
    fn dma_end_check(&mut self, cx: &BusCx) {
        if !self.is_for_dma() || self.has(DMACFG) || !cx.outside() {
            return;
        }
        let dma = &cx.shared::<Shared>().dma;
        let progress = dma.progress(&self.wiring.request_signal, Some(DMA_REQUEST));
        if progress.is_some_and(|dma| dma.left == 1) {
            let started = self.groups.map(|group| group.started);
            self.stop(REGULAR);
            for (group, started) in self.groups.iter_mut().zip(started) {
                group.started = started;
            }
            self.is_over = true;
        }
    }

    /// The offset of the register that an access is to.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the ADC with its clock disabled in RCC_APBENR2");
        }
        let offset = addr - self.base;
        // The DMA may read ADC_DR as a half-word.
        if size != Size::Word && !(size == Size::Half && offset == reg::DR) {
            return refused("a byte or half-word access to an ADC register");
        }
        Ok(offset)
    }
}

/// What a data register with `data` reads as.
fn defined(data: Option<u16>, cx: &mut BusCx) -> u32 {
    if data.is_none() {
        let by = "the ADC's result of a conversion of an unknown voltage";
        cx.report(Finding::undefined_register(cx.time(), by));
    }
    data.unwrap_or(0).into()
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        self.catch_up(cx)?;
        let result = self.noting(cx.cycle, |regs| regs.register_read(offset, cx));
        self.catch_up(cx)?;
        result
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
        if mode.is_some() && self.is_busy {
            return refused("Stop mode during an ADC conversion or calibration");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.stop(REGULAR);
        self.stop(INJECTED);
        (self.enabled, self.calibrated_at) = (false, None);
        self.clocks_hold(cx);
        let driven = self.driven;
        self.clone_from(initial);
        self.driven = driven;
        self.vrefbuf_follow(cx);
        self.outputs_drive(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
