//! The ADC: the PY32F030 Reference Manual V1.6 ("RM") chapter 14.
//!
//! The PY32F030 Datasheet V1.8 ("DS") has its limits, in sections 5.3.15 and
//! 5.3.18, and section 4 of Puya's application note AN1065 V1.6 what the ADC
//! needs that the manual does not say.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function calibrates and converts.
//!
//! Conversions (sections 14.3.6 to 14.3.12): ADSTART starts a sequence of the
//! channels that ADC_CHSELR selects, from the lowest up, or from the highest
//! down with SCANDIR. Each is sampled for the 3.5 to 239.5 cycles of the ADC's
//! clock that SMP selects, and converted in 12.5, 10.5, 8.5 or 6.5 more, as
//! RESSEL has it. EOSMP rises as the sampling ends, EOC as the result is in
//! ADC_DR, and EOSEQ with the last of the sequence. A conversion starts as the
//! one before it ends, or with WAIT once the last result was read or EOC was
//! cleared. CONT repeats the sequence. DISCEN converts one channel of it for
//! each ADSTART. Everything happens at the first edge of HCLK at or after its
//! time.
//!
//! With EXTEN, a hardware trigger starts each sequence, or with DISCEN each
//! conversion, once ADSTART is set (section 14.4): TRGO of TIM1 or TIM3 as
//! EXTSEL selects, rising, falling or both. One that comes during a conversion,
//! or with WAIT before the last result was read, is ignored. ADSTART and ADEN
//! stay set after a sequence, so that the next trigger starts another (the note
//! of section 14.3.11, which means EXTEN where it says EXTSEL, and Puya's
//! examples). With CONT the first trigger starts sequences without an end
//! (figure 14-9, whose title says "software trigger" but whose settings and
//! signals are those of a hardware one).
// TODO: measure on hardware how long after the trigger the sampling starts (the
// model: at once), and whether ADEN stays set as ADSTART does. Section 14.3.11
// says so of ADSTART alone.
//!
//! The ADC's clock is PCLK or the HSI, as CKMODE selects, divided by 1 to 64
//! (section 14.3.4). One outside the 1 to 12 MHz of DS table 5-25, or 6 MHz
//! with VCC below 2.3 V, is a finding.
//!
//! The result is the nearest code to 4095 × V / VCC (section 14.8), between 0
//! and 4095. V is the voltage of the pin's net as the sampling ends, whatever
//! the mode of its GPIO. A floating pin, or one at a voltage that nobody knows,
//! is a finding, and leaves ADC_DR without a defined value. The lower
//! resolutions give the upper bits of the 12, which stay where they are in
//! ADC_DR, four bits higher with ALIGN (section 14.5.1).
// TODO: measure on hardware: where ADC_DR has a result of 10, 8 or 6 bits. The
// table in section 14.5.1 puts them from bit 11 down, or 15 with ALIGN, and has
// seven bits for the 6. The macros of Puya's LL driver take them to be from bit
// 0 up without ALIGN, as on the STM32F0 that they come from.
//!
//! Channel 12 is the internal reference: the parameter VREFINT of the chip's
//! description. A conversion of it that ends its sampling within the 15 µs that
//! the reference takes to start, tstart_vrefint of DS table 5-28, is a finding,
//! as is one that takes less than the 20 µs that AN1065 section 4.3 asks for.
//!
//! Channel 11 is the temperature sensor, which puts out V30 at 30 °C and
//! Avg_Slope more for each degree above, parameters of the chip's description
//! from DS table 5-27. The test gives the temperature, as
//! [`Config::temperature`](crate::Config::temperature). A conversion of it that
//! samples for less than tS_temp, or ends its sampling within the 120 µs that
//! the sensor takes to start, tSTART, is a finding. Puya's HAL waits only 10 µs
//! after it sets TSEN.
//!
//! Production measures the sensor at 30 °C and 85 °C with VCC at 3.3 V, and
//! VREFINT, and programs the results into words that the chip's parameters give
//! here: see [`calibration`].
//!
//! ADEN enables the ADC, which takes 8 cycles of its clock (figure 14-2). A
//! conversion started within them waits for their end, but is a finding, as
//! AN1065 says that it affects the accuracy. Software cannot clear ADEN
//! (AN1065 section 4.1): the hardware does, together with ADSTART, as figures
//! 14-2 and 14-5 show. That is after a single sequence, after each conversion
//! with DISCEN, neither of them with a hardware trigger, and on ADSTP.
// TODO: measure on hardware: whether ADEN is cleared after each conversion
// with DISCEN too. AN1065 has it so for the "single mode". Firmware that sets
// ADEN again works either way, and firmware that does not faults here.
//!
//! ADCAL calibrates, with ADEN clear and the ADC on PCLK (section 14.3.2). The
//! model's ADC has no offset, so a calibration changes nothing but its flags.
//! AN1065 section 3 has firmware calibrate before it first uses the ADC. The
//! model does not check that.
// TODO: measure on hardware how long a calibration takes, with each CALSMP and
// CALSEL. No document says. The model has it take [`CALIBRATION`].
//!
//! OVR is set if EOC still is as a conversion ends. ADC_DR then keeps the old
//! result, or takes the new one with OVRMOD (section 14.5.2).
//!
//! DMA (section 14.5.5): EOC with DMAEN requests a read of ADC_DR on the signal
//! `<name>_DMA`, unless OVR is set. Without DMACFG, "one shot mode", the ADC
//! drops its conversion and the rest of the sequence once the DMA channel has
//! done its last transfer, and ADSTART stays set until ADSTP.
//!
//! The analog watchdog sets AWD for a result below LT or above HT, of all
//! channels or of AWDCH, comparing 12 bits (section 14.7). Its output is the
//! signal `<name>_AWD_OUT`, which SYSCFG can make TIM1's ETR: high from a
//! result outside the window until one inside it, whatever AWD is. As ADC_CR's
//! ADSTP "may clear" the output (section 14.7.1), and the end of a single
//! conversion clears ADEN, which would reset it, a high output is at an unknown
//! level from either on.
// TODO: measure on hardware what the output does then, and whether it falls as
// AWDEN is cleared (the model: yes).
//!
//! The interrupt is any flag of ADC_ISR whose bit in ADC_IER is set, from the
//! edge after the flag rises.
//!
//! Not modelled, and a fault: channel 4 of TIM1 as the hardware trigger
//! (TIM1_CC4), the temperature sensor without a temperature for it to measure,
//! and one that changes during the run.
// TODO: measure on hardware what TIM1_CC4 is: a pulse as channel 4 matches or
// captures, as the "event" of Puya's LL driver suggests, or OC4REF, which rises
// at another time in PWM mode.
//!
//! What the documents rule out or leave open is a fault too:
//!
//! - setting ADEN during a calibration or in the 4 cycles after it, and
//!   calibrating with ADEN set (section 14.3.3)
//! - ADSTART without ADEN, or without a channel, and ADSTP without ADSTART
//! - DISCEN with CONT, which section 14.10.4 prohibits
//! - writes to the settings while ADSTART is set, and to RESSEL and CKMODE
//!   while ADEN is (section 14.10)
//! - what AN1065 section 4.1 says fails: a change of the channels or from CONT
//!   to single conversions with ADEN set, channel 0 alone with CONT or DISCEN
//!   but without SCANDIR, and a watchdog on channel 0 alone
//! - a conversion while the pin of any channel is above VCC + 0.3 V, even of
//!   one that is not in use (AN1065 section 4.2)
//! - watchdog thresholds with bits set that the resolution lacks (table 14-3)
//! - the temperature sensor outside the -40 °C to 110 °C of the junction (DS
//!   table 5-4)

use std::ops::RangeInclusive;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_stm32::dmamux::ready_of;
use microsim_stm32::gate::Gate;
use microsim_stm32::timer::trigger_output_of;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, Voltages,
};

use crate::rcc::HSI;

/// The electrical characteristics of the model's driver on a net inside the
/// chip, which nothing outside it loads.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const ISR: u32 = 0x00;
    pub const IER: u32 = 0x04;
    pub const CR: u32 = 0x08;
    pub const CFGR1: u32 = 0x0C;
    pub const CFGR2: u32 = 0x10;
    pub const SMPR: u32 = 0x14;
    pub const TR: u32 = 0x20;
    pub const CHSELR: u32 = 0x28;
    pub const DR: u32 = 0x40;
    pub const CCSR: u32 = 0x44;
    pub const CCR: u32 = 0x308;
}

// ADC_ISR and ADC_IER, sections 14.10.1 and 14.10.2.
pub const EOSMP: u32 = 1 << 1;
pub const EOC: u32 = 1 << 2;
pub const EOSEQ: u32 = 1 << 3;
pub const OVR: u32 = 1 << 4;
pub const AWD: u32 = 1 << 7;
const FLAGS: u32 = EOSMP | EOC | EOSEQ | OVR | AWD;

// ADC_CR, section 14.10.3.
pub const ADEN: u32 = 1 << 0;
pub const ADSTART: u32 = 1 << 2;
pub const ADSTP: u32 = 1 << 4;
pub const ADCAL: u32 = 1 << 31;

// ADC_CFGR1, section 14.10.4.
pub const DMAEN: u32 = 1 << 0;
pub const DMACFG: u32 = 1 << 1;
pub const SCANDIR: u32 = 1 << 2;
pub const RESSEL: u32 = 0b11 << 3;
pub const ALIGN: u32 = 1 << 5;
pub const EXTSEL: u32 = 0b111 << 6;
pub const EXTSEL_TIM1_TRGO: u32 = 0b000 << 6;
pub const EXTSEL_TIM1_CC4: u32 = 0b001 << 6;
pub const EXTSEL_TIM3_TRGO: u32 = 0b011 << 6;
pub const EXTEN: u32 = 0b11 << 10;
pub const EXTEN_RISING: u32 = 0b01 << 10;
pub const EXTEN_FALLING: u32 = 0b10 << 10;
pub const OVRMOD: u32 = 1 << 12;
pub const CONT: u32 = 1 << 13;
pub const WAIT: u32 = 1 << 14;
pub const DISCEN: u32 = 1 << 16;
pub const AWDSGL: u32 = 1 << 22;
pub const AWDEN: u32 = 1 << 23;
pub const AWDCH: u32 = 0xF << 26;
const CFGR1_BITS: u32 = DMAEN
    | DMACFG
    | SCANDIR
    | RESSEL
    | ALIGN
    | EXTSEL
    | EXTEN
    | OVRMOD
    | CONT
    | WAIT
    | DISCEN
    | AWDSGL
    | AWDEN
    | AWDCH;

/// `CKMODE[3:0]` in ADC_CFGR2, section 14.10.5. Its top bit selects the HSI.
pub const CKMODE: u32 = 0xF << 28;
const CKMODE_HSI: u32 = 1 << 31;

/// SMP in ADC_SMPR, section 14.10.6.
const SMP: u32 = 0b111;

/// HT and LT in ADC_TR, section 14.10.7.
const TR_BITS: u32 = 0x0FFF_0FFF;
const TR_RESET: u32 = 0x0FFF_0000;

/// The channels in ADC_CHSELR: ADC_IN0 to ADC_IN9, the temperature sensor and
/// VREFINT. Section 14.10.8.
const CHANNELS: u32 = 0x3FF | 1 << TEMPERATURE | 1 << VREFINT;
const TEMPERATURE: usize = 11;
const VREFINT: usize = 12;

// ADC_CCSR, section 14.10.10.
pub const CALSEL: u32 = 1 << 11;
pub const CALSMP: u32 = 0b11 << 12;
pub const CALFAIL: u32 = 1 << 30;
pub const CALON: u32 = 1 << 31;

// ADC_CCR, section 14.10.11.
pub const VREFEN: u32 = 1 << 22;
pub const TSEN: u32 = 1 << 23;

/// Half cycles of the ADC's clock in the sampling time that SMP selects.
/// Section 14.10.6.
const SAMPLING: [u64; 8] = [7, 11, 15, 27, 57, 83, 143, 479];

/// Half cycles of the ADC's clock in the conversion after the sampling, by
/// RESSEL. Section 14.4.1.
const CONVERTING: [u64; 4] = [25, 21, 17, 13];

/// Half cycles of the ADC's clock that the ADC takes to start after ADEN.
/// Figure 14-2: "8T Setup".
const SET_UP: u64 = 16;

/// Half cycles of the ADC's clock that a calibration takes. The model's choice,
/// as no document has it.
const CALIBRATION: u64 = 200;

/// Half cycles of the ADC's clock after a calibration in which ADEN cannot be
/// set. Section 14.3.3.
const AFTER_CALIBRATION: u64 = 8;

/// tstart_vrefint, at most. DS table 5-28.
const VREFINT_START: Time = Time::from_us(15);

/// The least time that a conversion of VREFINT may take. AN1065 section 4.3.
const VREFINT_CONVERSION: Time = Time::from_us(20);

/// tSTART of the temperature sensor, at most. DS table 5-27.
const TEMPERATURE_START: Time = Time::from_us(120);

/// TJ of the x7 parts. DS table 5-4. The x6 parts end at 90 °C.
const JUNCTION: RangeInclusive<f64> = -40.0..=110.0;

/// The code of a full-scale input. Section 14.8.
const FULL_SCALE: f64 = 4095.0;

/// What reads of the inputs are reported as.
const BY: &str = "an ADC input";

/// The factory's words with measurements of a typical chip: TS_CAL1, TS_CAL2
/// and the voltage of VREFINT. See [`calibration`].
pub const FACTORY: [(u32, u32); 3] = [(TS_CAL1, 943), (TS_CAL2, 1114), (VREFINT_CAL, 0x1200_EDFF)];
const TS_CAL1: u32 = 0x1FFF_0F14;
const TS_CAL2: u32 = 0x1FFF_0F18;
const VREFINT_CAL: u32 = 0x1FFF_0E20;

/// The temperature sensor of a chip.
#[derive(Clone, Copy, Debug)]
struct Sensor {
    /// V30, in volts.
    v30: f64,
    /// Avg_Slope, in volts for each degree.
    slope: f64,
}

impl Sensor {
    fn new(voltages: &Voltages) -> Sensor {
        let volts = |symbol| voltages.get(symbol).expect("the chip has a sensor").as_volts();
        Sensor { v30: volts("V30"), slope: volts("Avg_Slope") }
    }

    /// Its voltage at a temperature in °C.
    fn volts(self, celsius: f64) -> f64 {
        self.v30 + self.slope * (celsius - 30.0)
    }
}

/// What production measures of a chip with the parameters `voltages`, as the
/// words of [`FACTORY`] have it.
///
/// TS_CAL1 and TS_CAL2 are the ADC's results for the temperature sensor at 30
/// °C and 85 °C (section 4.5.2). Puya's LL driver has them measured with VCC at
/// 3.3 V. On the x7 parts of the PY32F003, for up to 105 °C, TS_CAL2 is at 105
/// °C, by section 14.8 of its Reference Manual V1.5.
///
/// The upper half of the word at 0x1FFF_0E20 has VREFINT in millivolts as four
/// BCD digits, and the lower half its complement (AN1065 V1.6 section 4.3 and
/// appendix 2).
// TODO: check on hardware whether TS_CAL2 of the PY32F030's x7 parts is at 105
// °C too. The PY32F030 Reference Manual V1.6 and the LL driver know only 85 °C.
pub fn calibration(chip: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    let sensor = Sensor::new(voltages);
    let high = if chip.chip == "PY32F003" && is_x7(&chip.name) { 105.0 } else { 85.0 };
    let result = |celsius| u32::from(code(sensor.volts(celsius), 3.3));
    let vrefint = voltages.get("VREFINT").expect("the chip has a VREFINT").as_uv();
    let digits = format!("{:04}", (vrefint + 500) / 1000);
    let bcd = u32::from_str_radix(&digits, 16).expect("digits");
    vec![
        (TS_CAL1, result(30.0)),
        (TS_CAL2, result(high)),
        (VREFINT_CAL, bcd << 16 | (!bcd & 0xFFFF)),
    ]
}

/// Whether the part `name` is one for up to 105 °C, such as the PY32F003F68P7-E
/// (DS chapter 7).
fn is_x7(name: &str) -> bool {
    name.split('-').next().is_some_and(|name| name.ends_with('7'))
}

/// The ADC's 12-bit result for `volts` with VCC at `vcc`. Section 14.8.
fn code(volts: f64, vcc: f64) -> u16 {
    (FULL_SCALE * volts / vcc).round().clamp(0.0, FULL_SCALE) as u16
}

/// The registers of the ADC, with the reset values of section 14.10.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "SMPR", offset: reg::SMPR, reset: Some(0) },
    ModelledRegister { name: "TR", offset: reg::TR, reset: Some(TR_RESET) },
    ModelledRegister { name: "CHSELR", offset: reg::CHSELR, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CCSR", offset: reg::CCSR, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
];

/// Add the ADC, with its DMA request `<name>_DMA`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the ADC has one interrupt") };
    let signal = format!("{name}_DMA");
    let ts_temp = chip.parameters.iter().find(|parameter| parameter.symbol == "tS_temp");
    let ts_temp = ts_temp.and_then(|parameter| parameter.time()?.minimum);
    let request = cx.signal(&signal);
    let watchdog = cx.signal(&format!("{name}_AWD_OUT"));
    let trigger = |timer| {
        let there = chip.peripherals.iter().any(|peripheral| peripheral.name == timer);
        there.then(|| cx.signal(&trigger_output_of(timer)))
    };
    let triggers = ["TIM1", "TIM3"].map(trigger);
    let wiring = Wiring {
        request: cx.sim.add_driver(request, INTERNAL),
        watchdog: cx.sim.add_driver(watchdog, INTERNAL),
        ready: cx.signal(&ready_of(&signal)),
        triggers,
        rails: cx.sim.rails(cx.sim.component()),
        vrefint: cx.voltages.get("VREFINT").expect("the chip has a VREFINT").as_volts(),
        sensor: Sensor::new(&cx.voltages),
        ts_temp: ts_temp.expect("the chip has a tS_temp"),
        temperature: cx.temperature,
    };
    let regs = Regs::new(description, cx.gate(name), irq, wiring);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// What the ADC is connected to.
#[derive(Debug)]
struct Wiring {
    /// The DMA request.
    request: DriverId,
    /// The analog watchdog's output.
    watchdog: DriverId,
    /// High while an enabled DMA channel with items left serves the request.
    ready: NetId,
    /// TRGO of TIM1 and of TIM3, on a chip with them.
    triggers: [Option<NetId>; 2],
    rails: Option<Rails>,
    /// This chip's internal reference, in volts.
    vrefint: f64,
    sensor: Sensor,
    /// The least sampling time of the sensor.
    ts_temp: Time,
    /// The temperature of the die, in °C, if the test gives it.
    temperature: Option<f64>,
}

/// Calibrate and convert as ADC_CR asks.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        if let Some(end) = cx.regs(|regs| regs.calibrating) {
            cx.until(end).await;
            cx.access(Regs::calibrated);
        }
        if cx.regs(|regs| regs.adstart) {
            let run = Run::new(&cx);
            if let Err(Broken::DmaDone) = run.sequence().await {
                // "The scan sequence is stopped and reset", section 14.5.5.1.
                cx.regs(|regs| regs.next = None);
                while run.check().is_ok() {
                    cx.written().await;
                }
            }
            continue;
        }
        cx.written().await;
    }
}

/// Why a run of conversions broke off.
enum Broken {
    /// By ADSTP.
    Stopped,
    /// The DMA did its last transfer, in one-shot mode.
    DmaDone,
}

/// The conversions from one ADSTART on.
struct Run<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::starts`] when the run began.
    starts: u64,
    clock: AdcClock,
    sampling: u64,
    converting: u64,
}

impl<'a> Run<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        cx.access(|regs, bus| Run {
            cx,
            starts: regs.starts,
            clock: regs.clock(bus),
            sampling: SAMPLING[(regs.smpr & SMP) as usize],
            converting: CONVERTING[regs.resolution()],
        })
    }

    /// Whether ADSTART is still set, as when the run began.
    fn check(&self) -> Result<(), Broken> {
        let going = self.cx.regs(|regs| regs.adstart && regs.starts == self.starts);
        if going { Ok(()) } else { Err(Broken::Stopped) }
    }

    /// Fail once the DMA has done its last transfer, in one-shot mode.
    fn check_dma(&self) -> Result<(), Broken> {
        let served = self.cx.level(self.cx.regs(|regs| regs.wiring.ready)) == Level::High;
        let done = self.cx.regs(|regs| regs.dma_done(served));
        if done { Err(Broken::DmaDone) } else { Ok(()) }
    }

    /// Wait until `cycle`, or for ever.
    async fn until(&self, cycle: u64) -> Result<(), Broken> {
        let ready = self.cx.regs(|regs| regs.wiring.ready);
        loop {
            self.check()?;
            self.check_dma()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            first([self.cx.until(cycle), self.cx.written(), self.cx.changed(ready)]).await;
        }
    }

    /// Wait for a hardware trigger on the signal `net`: for it to rise, to fall
    /// or either.
    async fn triggered(&self, net: NetId, [rising, falling]: [bool; 2]) -> Result<(), Broken> {
        let ready = self.cx.regs(|regs| regs.wiring.ready);
        let mut level = self.cx.level(net);
        loop {
            first([self.cx.written(), self.cx.changed(net), self.cx.changed(ready)]).await;
            self.check()?;
            self.check_dma()?;
            let before = std::mem::replace(&mut level, self.cx.level(net));
            if level != before
                && ((rising && level == Level::High) || (falling && level == Level::Low))
            {
                return Ok(());
            }
        }
    }

    /// Convert until ADSTART is cleared.
    async fn sequence(&self) -> Result<(), Broken> {
        // The conversions are timed from here, so that no rounding adds up.
        let mut from = self.cx.now().max(self.cx.regs(|regs| regs.ready_at));
        let mut halves = 0;
        let mut idle = true;
        loop {
            if self.cx.regs(|regs| regs.waits()) {
                while self.cx.regs(|regs| regs.waits()) {
                    // A read of ADC_DR wakes this too.
                    first([self.cx.written()]).await;
                    self.check()?;
                }
                (from, halves) = (self.cx.now().max(from), 0);
            }
            let trigger = self.cx.regs(|regs| regs.trigger());
            if let Some((net, edges)) = trigger.filter(|_| idle) {
                self.triggered(net, edges).await?;
                (from, halves) = (self.cx.now().max(from), 0);
            }
            let channel = self.cx.regs(|regs| regs.channel());
            halves += self.sampling;
            self.until(from + self.clock.cycles(halves)).await?;
            let took = (self.sampling, self.converting);
            let code = self.access(|regs, bus| regs.sample(channel, took, bus));
            halves += self.converting;
            self.until(from + self.clock.cycles(halves)).await?;
            let ended = self.access(|regs, bus| Ok(regs.done(channel, code.flatten(), bus)));
            self.check()?;
            idle = ended == Some(true);
        }
    }

    /// Do something to the registers, unless the clock changed since the run
    /// began, and raise what fault there is.
    fn access<T>(
        &self,
        act: impl FnOnce(&mut Regs, &mut BusCx) -> Result<T, PeripheralFault>,
    ) -> Option<T> {
        let result = self.cx.access(|regs, bus| {
            if regs.clock(bus) != self.clock {
                return Err(PeripheralFault::Unmodelled {
                    what: "a change of HCLK or the HSI during an ADC conversion on the HSI",
                });
            }
            let cycle = bus.cycle;
            let result = regs.noting(cycle, |regs| act(regs, bus));
            regs.drive_outputs(bus);
            result
        });
        result.map_err(|fault| self.cx.fault(fault)).ok()
    }
}

/// The ADC's clock, against HCLK: half a cycle of it is `cycles / per` cycles
/// of HCLK. On PCLK that stays the same as HCLK changes, and on the HSI it does
/// not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct AdcClock {
    cycles: u64,
    per: u64,
}

impl AdcClock {
    /// The cycles of HCLK until its first edge at or after `halves` half cycles
    /// of the ADC's clock.
    fn cycles(self, halves: u64) -> u64 {
        (halves * self.cycles).div_ceil(self.per)
    }

    /// Its frequency with HCLK at `hclk`, in Hz.
    fn hz(self, hclk: u64) -> u64 {
        hclk * self.per / (2 * self.cycles)
    }
}

/// The registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Arc<Wiring>,
    isr: u32,
    ier: u32,
    aden: bool,
    adstart: bool,
    cfgr1: u32,
    cfgr2: u32,
    smpr: u32,
    tr: u32,
    chselr: u32,
    /// ADC_DR, if it holds a defined value.
    dr: Option<u16>,
    ccsr: u32,
    ccr: u32,
    /// When a calibration under way ends.
    calibrating: Option<u64>,
    /// The cycle from which ADEN can be set after a calibration, and from which
    /// a conversion can start after ADEN.
    ready_at: u64,
    /// When VREFEN was set, while it is.
    vrefint_since: Option<Time>,
    /// When TSEN was set, while it is.
    sensor_since: Option<Time>,
    /// Counts ADSTART being set, so that a run of conversions can tell its own.
    starts: u64,
    /// The channel to convert next, inside a sequence.
    next: Option<usize>,
    /// The DMA served the request when last looked at.
    served: bool,
    /// The level of the DMA request.
    requested: Option<bool>,
    /// The analog watchdog's output, and what it was last driven to.
    watchdog: Drive,
    watchdog_driven: Option<Drive>,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    interrupted_before: bool,
    changed_at: u64,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Report a conversion that is over too soon to be accurate.
fn hasty(by: &'static str, cx: &mut BusCx) {
    let (kind, time) = (FindingKind::SetupTime, cx.time());
    cx.report(Finding { kind, net: None, time, by, component: () });
}

impl Regs {
    fn new(description: &PeripheralDescription, gate: Gate, irq: u32, wiring: Wiring) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            irq,
            wiring: Arc::new(wiring),
            isr: 0,
            ier: 0,
            aden: false,
            adstart: false,
            cfgr1: 0,
            cfgr2: 0,
            smpr: 0,
            tr: TR_RESET,
            chselr: 0,
            dr: Some(0),
            ccsr: 0,
            ccr: 0,
            calibrating: None,
            ready_at: 0,
            vrefint_since: None,
            sensor_since: None,
            starts: 0,
            next: None,
            served: false,
            requested: None,
            watchdog: Drive::Low,
            watchdog_driven: None,
            interrupted_before: false,
            changed_at: 0,
        }
    }

    /// RESSEL.
    fn resolution(&self) -> usize {
        ((self.cfgr1 & RESSEL) >> 3) as usize
    }

    /// The bits of the 12 that a result has at the resolution.
    fn raw_mask(&self) -> u16 {
        0xFFF & !((1 << (2 * self.resolution())) - 1)
    }

    /// The ADC's clock as CKMODE selects it. The HSI has to be on for a
    /// selection of it: [`Regs::enable`] checks.
    fn clock(&self, cx: &BusCx) -> AdcClock {
        let shared = cx.shared::<Shared>();
        let divider = 1 << ((self.cfgr2 & CKMODE) >> 28 & 0b111);
        if self.cfgr2 & CKMODE_HSI == 0 {
            return AdcClock { cycles: shared.clocks.apb_divider() * divider, per: 2 };
        }
        let hsi = shared.hsi.map_or(1, |index| HSI[index]);
        let (cycles, per) = (shared.clocks.hclk() * divider, 2 * hsi);
        // In lowest terms, so that hours of conversions do not overflow.
        let mut common = (cycles, per);
        while common.1 != 0 {
            common = (common.1, common.0 % common.1);
        }
        AdcClock { cycles: cycles / common.0, per: per / common.0 }
    }

    /// The frequency of the ADC's clock now, in Hz.
    fn hz(&self, cx: &BusCx) -> u64 {
        self.clock(cx).hz(cx.shared::<Shared>().clocks.hclk())
    }

    /// VCC, which a source holds.
    fn vcc(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(rails.vcc, rails.gnd));
        volts.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for VCC" })
    }

    /// Hold PCLK and the gate while the ADC runs.
    fn hold(&self, on: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.hold_pclk(on);
        shared.gates.hold(self.gate, on);
    }

    // ---- conversions ----

    /// Whether the next conversion waits for ADC_DR to be read (section
    /// 14.6.1).
    fn waits(&self) -> bool {
        self.adstart && self.cfgr1 & WAIT != 0 && self.isr & EOC != 0
    }

    /// The channel after `after` in the sequence, or its first.
    fn following(&self, after: Option<usize>) -> Option<usize> {
        let selected = |channel: &usize| self.chselr >> channel & 1 != 0;
        let mut channels = 0..32;
        if self.cfgr1 & SCANDIR != 0 {
            channels
                .rfind(|channel| selected(channel) && after.is_none_or(|after| *channel < after))
        } else {
            channels.find(|channel| selected(channel) && after.is_none_or(|after| *channel > after))
        }
    }

    /// The channel to convert now.
    fn channel(&self) -> usize {
        self.next.or_else(|| self.following(None)).expect("ADSTART needs a channel")
    }

    /// Whether the DMA has done its last transfer in one-shot mode, by whether
    /// a channel serves the ADC now.
    fn dma_done(&mut self, served: bool) -> bool {
        let was = std::mem::replace(&mut self.served, served);
        was && !served && self.cfgr1 & (DMAEN | DMACFG) == DMAEN
    }

    /// Refuse a conversion while the pin of any channel is above VCC + 0.3 V:
    /// AN1065 section 4.2 has the ADC sample wrongly then, "even if the ADC
    /// channel is not configured".
    fn check_pins(&self, vcc: f64, cx: &BusCx) -> Result<(), PeripheralFault> {
        let volts = |channel| {
            let rails = self.wiring.rails?;
            cx.nets.voltage(Regs::net(channel, cx), rails.gnd)
        };
        if (0..10).filter_map(volts).any(|volts| volts > vcc + 0.3) {
            return undefined("an ADC conversion with an ADC pin at more than VCC + 0.3 V");
        }
        Ok(())
    }

    /// The net of ADC_IN0 to ADC_IN9, on PA0 to PA7, PB0 and PB1 (DS table
    /// 3-2).
    fn net(channel: usize, cx: &BusCx) -> NetId {
        let (port, pin) = if channel < 8 { ('A', channel) } else { ('B', channel - 8) };
        cx.shared::<Shared>().inputs[&port].pads[pin].net
    }

    /// The voltage of ADC_IN0 to ADC_IN9, if it is known.
    fn pin(&self, channel: usize, cx: &mut BusCx) -> Option<f64> {
        let net = Regs::net(channel, cx);
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(net, rails.gnd));
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// VREFINT, in a conversion that takes `halves` half cycles of the ADC's
    /// clock.
    fn reference(&self, halves: u64, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let Some(since) = self.vrefint_since else {
            return undefined("a conversion of VREFINT with VREFEN clear");
        };
        if self.lasting(halves, cx) < VREFINT_CONVERSION {
            hasty("an ADC conversion of VREFINT in less than 20 us", cx);
        }
        if cx.time() < since + VREFINT_START {
            hasty("an ADC conversion of VREFINT within 15 us of VREFEN", cx);
        }
        Ok(self.wiring.vrefint)
    }

    /// The voltage of the temperature sensor, sampled for `halves` half cycles
    /// of the ADC's clock.
    fn sensor(&self, halves: u64, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let Some(since) = self.sensor_since else {
            return undefined("a conversion of the temperature sensor with TSEN clear");
        };
        let Some(celsius) = self.wiring.temperature else {
            return refused(
                "the ADC's temperature sensor without a temperature for it to measure \
                 (Config::temperature)",
            );
        };
        if !JUNCTION.contains(&celsius) {
            return undefined("the ADC's temperature sensor outside -40 to 110 degrees C");
        }
        if self.lasting(halves, cx) < self.wiring.ts_temp {
            hasty("an ADC sample of the temperature sensor shorter than tS_temp", cx);
        }
        if cx.time() < since + TEMPERATURE_START {
            hasty("an ADC conversion of the temperature sensor within 120 us of TSEN", cx);
        }
        Ok(self.wiring.sensor.volts(celsius))
    }

    /// How long `halves` half cycles of the ADC's clock take.
    fn lasting(&self, halves: u64, cx: &BusCx) -> Time {
        Time::from_ps(halves * 500_000_000_000 / self.hz(cx))
    }

    /// Sample `channel` as its sampling ends, and set EOSMP. The 12-bit code,
    /// if the voltage is known. The sampling took `sampling` half cycles of the
    /// ADC's clock, and the rest of the conversion will take `converting`.
    fn sample(
        &mut self,
        channel: usize,
        (sampling, converting): (u64, u64),
        cx: &mut BusCx,
    ) -> Result<Option<u16>, PeripheralFault> {
        let vcc = self.vcc(cx)?;
        self.check_pins(vcc, cx)?;
        let volts = match channel {
            VREFINT => Some(self.reference(sampling + converting, cx)?),
            TEMPERATURE => Some(self.sensor(sampling, cx)?),
            channel => self.pin(channel, cx),
        };
        self.isr |= EOSMP;
        Ok(volts.map(|volts| code(volts, vcc)))
    }

    /// The conversion of `channel` ends, with the 12-bit `code` if it is known:
    /// load ADC_DR, set the flags, and go on as the mode says. Whether the next
    /// conversion has to be started, by ADSTART or a hardware trigger.
    fn done(&mut self, channel: usize, code: Option<u16>, cx: &mut BusCx) -> bool {
        let raw = code.map(|code| code & self.raw_mask());
        if self.isr & EOC == 0 || self.cfgr1 & OVRMOD != 0 {
            self.dr = raw.map(|raw| if self.cfgr1 & ALIGN != 0 { raw << 4 } else { raw });
        }
        if self.isr & EOC != 0 {
            self.isr |= OVR;
        }
        self.isr |= EOC;
        if self.watched(channel) {
            self.watchdog = match raw {
                Some(raw) if self.outside(raw) => Drive::High,
                Some(_) => Drive::Low,
                None => Drive::Unknown,
            };
            if self.watchdog == Drive::High {
                self.isr |= AWD;
            }
        }
        self.next = self.following(Some(channel));
        let last = self.next.is_none();
        if last {
            self.isr |= EOSEQ;
        }
        let ended = self.cfgr1 & DISCEN != 0 || (last && self.cfgr1 & CONT == 0);
        if ended && self.cfgr1 & EXTEN == 0 {
            self.stop(cx);
        }
        ended
    }

    /// The signal of the hardware trigger, if EXTEN enables it, and whether it
    /// triggers as it rises and as it falls (section 14.4).
    fn trigger(&self) -> Option<(NetId, [bool; 2])> {
        let edges = [0, 1].map(|bit| self.cfgr1 & EXTEN & 1 << (10 + bit) != 0);
        if edges == [false; 2] {
            return None;
        }
        let [tim1, tim3] = self.wiring.triggers;
        let net = if self.cfgr1 & EXTSEL == EXTSEL_TIM1_TRGO { tim1 } else { tim3 };
        Some((net.expect("ADC_CFGR1 takes no other source"), edges))
    }

    /// Refuse the hardware trigger that `value`, an ADC_CFGR1, enables, unless
    /// the chip has it and it is modelled (table 14-2).
    fn check_trigger(&self, value: u32) -> Result<(), PeripheralFault> {
        match value & EXTSEL {
            _ if value & EXTEN == 0 => Ok(()),
            EXTSEL_TIM1_TRGO => Ok(()),
            EXTSEL_TIM1_CC4 => refused("TIM1_CC4 as the hardware trigger of the ADC (EXTSEL)"),
            EXTSEL_TIM3_TRGO if self.wiring.triggers[1].is_some() => Ok(()),
            _ => refused("a reserved hardware trigger of the ADC (EXTSEL)"),
        }
    }

    /// Whether the analog watchdog watches `channel` (table 14-4).
    fn watched(&self, channel: usize) -> bool {
        let all = self.cfgr1 & AWDSGL == 0;
        self.cfgr1 & AWDEN != 0 && (all || (self.cfgr1 & AWDCH) >> 26 == channel as u32)
    }

    /// Whether a result is outside the window of ADC_TR.
    fn outside(&self, raw: u16) -> bool {
        let raw = u32::from(raw);
        raw < self.tr & 0xFFF || raw > self.tr >> 16
    }

    /// The hardware clears ADSTART and ADEN.
    fn stop(&mut self, cx: &mut BusCx) {
        self.adstart = false;
        self.aden = false;
        if self.watchdog == Drive::High {
            self.watchdog = Drive::Unknown;
        }
        self.hold(false, cx);
    }

    /// The calibration is done.
    fn calibrated(&mut self, cx: &mut BusCx) {
        self.calibrating = None;
        self.ready_at = cx.cycle + self.clock(cx).cycles(AFTER_CALIBRATION);
        self.hold(false, cx);
    }

    // ---- interrupts and DMA ----

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.isr & self.ier != 0;
        let result = change(self);
        if (self.isr & self.ier != 0) != before && self.changed_at != cycle {
            self.interrupted_before = before;
            self.changed_at = cycle;
        }
        result
    }

    /// Drive the DMA request and the watchdog's output, if they changed.
    fn drive_outputs(&mut self, cx: &mut BusCx) {
        if self.watchdog_driven != Some(self.watchdog) {
            self.watchdog_driven = Some(self.watchdog);
            cx.drive(self.wiring.watchdog, self.watchdog);
        }
        let level = self.cfgr1 & DMAEN != 0 && self.isr & (EOC | OVR) == EOC;
        if self.requested != Some(level) {
            self.requested = Some(level);
            cx.drive(self.wiring.request, if level { Drive::High } else { Drive::Low });
        }
    }

    // ---- registers ----

    fn read_register(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        Ok(match offset {
            reg::ISR => self.isr,
            reg::IER => self.ier,
            reg::CR => {
                bit(self.aden, ADEN)
                    | bit(self.adstart, ADSTART)
                    | bit(self.calibrating.is_some(), ADCAL)
            }
            reg::CFGR1 => self.cfgr1,
            reg::CFGR2 => self.cfgr2,
            reg::SMPR => self.smpr,
            reg::TR => self.tr,
            reg::CHSELR => self.chselr,
            reg::DR => {
                // The next conversion may be waiting for this read.
                cx.wake();
                self.isr &= !EOC;
                if self.dr.is_none() {
                    let by = "ADC_DR after a conversion of an unknown voltage";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                u32::from(self.dr.unwrap_or(0))
            }
            reg::CCSR => self.ccsr | bit(self.calibrating.is_some(), CALON),
            reg::CCR => self.ccr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Set ADCAL, ADEN, ADSTP or ADSTART. Writing 0 to them does nothing.
    fn write_cr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & ADCAL != 0 && self.calibrating.is_none() {
            if self.aden || value & ADEN != 0 {
                return undefined("ADCAL with ADEN set");
            }
            if self.cfgr2 & CKMODE_HSI != 0 {
                return undefined("ADCAL with the ADC on the HSI, not PCLK");
            }
            self.ccsr &= !CALFAIL;
            self.calibrating = Some(cx.cycle + self.clock(cx).cycles(CALIBRATION));
            self.hold(true, cx);
        }
        let was_enabled = self.aden;
        if value & ADEN != 0 && !self.aden {
            self.enable(cx)?;
        }
        if value & ADSTP != 0 {
            if !self.adstart {
                return undefined("ADSTP with ADSTART clear");
            }
            self.next = None;
            self.stop(cx);
        } else if value & ADSTART != 0 && !self.adstart {
            if !was_enabled {
                return undefined(
                    "ADSTART with ADEN clear, which the hardware clears after a single sequence",
                );
            }
            self.start(cx)?;
        }
        Ok(())
    }

    /// Set ADEN.
    fn enable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.calibrating.is_some() || cx.cycle < self.ready_at {
            return undefined("ADEN set in a calibration or the 4 ADC clock cycles after it");
        }
        if self.cfgr2 & CKMODE_HSI != 0 && cx.shared::<Shared>().hsi.is_none() {
            return undefined("the ADC on the HSI, which is off");
        }
        self.aden = true;
        self.ready_at = cx.cycle + self.clock(cx).cycles(SET_UP);
        self.hold(true, cx);
        Ok(())
    }

    /// Set ADSTART.
    fn start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mode = self.cfgr1;
        if self.chselr == 0 {
            return undefined("ADSTART with no channel in ADC_CHSELR");
        }
        if self.chselr == 1 && mode & (CONT | DISCEN) != 0 && mode & SCANDIR == 0 {
            return undefined(
                "converting ADC channel 0 alone with CONT or DISCEN but without SCANDIR, which \
                 AN1065 says fails",
            );
        }
        if mode & AWDEN != 0 {
            if mode & AWDSGL != 0 && mode & AWDCH == 0 {
                return undefined(
                    "an ADC watchdog on channel 0 alone, which AN1065 says has no effect",
                );
            }
            let low = u32::from(!self.raw_mask() & 0xFFF);
            // HT's reset value is the top of the range, whatever the
            // resolution.
            if self.tr & low != 0 || (self.tr >> 16 & low != 0 && self.tr >> 16 != 0xFFF) {
                return undefined("thresholds in ADC_TR with bits that the resolution lacks");
            }
        }
        let (hz, vcc) = (self.hz(cx), self.vcc(cx)?);
        let most = if vcc < 2.3 { 6_000_000 } else { 12_000_000 };
        if !(1_000_000..=most).contains(&hz) {
            let (kind, time) = (FindingKind::ClockFrequency, cx.time());
            let by = "the ADC, whose clock is outside its range";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        if cx.cycle < self.ready_at {
            cx.report(Finding::busy(cx.time(), "the ADC, within 8 clock cycles of ADEN"));
        }
        self.adstart = true;
        self.starts += 1;
        self.served = false;
        Ok(())
    }

    fn write_cfgr1(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let changed = self.cfgr1 ^ value;
        if self.adstart && changed & !DMAEN != 0 {
            return undefined("a write to ADC_CFGR1 with ADSTART set");
        }
        if self.aden && changed & RESSEL != 0 {
            return undefined("a change of RESSEL with ADEN set");
        }
        if self.aden && changed & !value & CONT != 0 {
            return undefined("clearing CONT with ADEN set, which AN1065 says fails");
        }
        if value & (CONT | DISCEN) == CONT | DISCEN {
            return undefined("CONT together with DISCEN in ADC_CFGR1");
        }
        self.check_trigger(value)?;
        if value & AWDEN != 0 && CHANNELS >> ((value & AWDCH) >> 26) & 1 == 0 {
            return refused("a reserved channel in AWDCH");
        }
        if changed & SCANDIR != 0 {
            self.next = None;
        }
        if value & AWDEN == 0 {
            self.watchdog = Drive::Low;
        }
        self.cfgr1 = value;
        Ok(())
    }

    fn write_cfgr2(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.aden || self.calibrating.is_some() {
            return undefined("a write to ADC_CFGR2 with ADEN or ADCAL set");
        }
        if value >> 28 & 0b111 == 0b111 {
            return refused("a reserved CKMODE in ADC_CFGR2");
        }
        self.cfgr2 = value;
        Ok(())
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let bits = match offset {
            reg::ISR | reg::IER => FLAGS,
            reg::CR => ADCAL | ADSTP | ADSTART | ADEN,
            reg::CFGR1 => CFGR1_BITS,
            reg::CFGR2 => CKMODE,
            reg::SMPR => SMP,
            reg::TR => TR_BITS,
            reg::CHSELR => CHANNELS,
            reg::DR => 0xFFFF,
            reg::CCSR => CALON | CALFAIL | CALSMP | CALSEL,
            reg::CCR => TSEN | VREFEN,
            offset => return Err(self.names.no_model(offset)),
        };
        if value & !bits != 0 {
            return refused("a reserved bit of an ADC register");
        }
        if self.adstart && matches!(offset, reg::IER | reg::SMPR | reg::TR | reg::CHSELR | reg::CCR)
        {
            return undefined("a write to the ADC's settings with ADSTART set");
        }
        match offset {
            reg::ISR => self.isr &= !value,
            reg::IER => self.ier = value,
            reg::CR => self.write_cr(value, cx)?,
            reg::CFGR1 => self.write_cfgr1(value)?,
            reg::CFGR2 => self.write_cfgr2(value)?,
            reg::SMPR => self.smpr = value,
            reg::TR => self.tr = value,
            reg::CHSELR if self.chselr != value => {
                if self.aden {
                    return undefined(
                        "a change of the ADC's channels with ADEN set, which AN1065 says fails",
                    );
                }
                self.chselr = value;
                self.next = None;
            }
            reg::CCSR => {
                if self.calibrating.is_some() {
                    return undefined("a write to ADC_CCSR during a calibration");
                }
                self.ccsr = value & (CALSMP | CALSEL) | self.ccsr & CALFAIL & !value;
            }
            reg::CCR => {
                let since = |bit, was: Option<Time>| {
                    (value & bit != 0).then(|| was.unwrap_or_else(|| cx.time()))
                };
                self.vrefint_since = since(VREFEN, self.vrefint_since);
                self.sensor_since = since(TSEN, self.sensor_since);
                self.ccr = value;
            }
            // ADC_DR is read-only.
            _ => {}
        }
        Ok(())
    }

    /// The offset of the register that an access is to.
    fn check_access(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the ADC with its clock disabled in RCC_APBENR2");
        }
        let offset = addr - self.base;
        // The DMA reads ADC_DR as a half-word in Puya's examples.
        if size != Size::Word && !(size == Size::Half && offset == reg::DR) {
            return refused("a byte or half-word access to an ADC register");
        }
        Ok(offset)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.check_access(addr, size, cx)?;
        let result = self.noting(cx.cycle, |regs| regs.read_register(offset, cx));
        self.drive_outputs(cx);
        result
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.check_access(addr, size, cx)?;
        let result = self.noting(cx.cycle, |regs| regs.write_register(offset, value, cx));
        self.drive_outputs(cx);
        result
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let now = self.isr & self.ier != 0;
        let requested = if cycle > self.changed_at { now } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && (self.adstart || self.calibrating.is_some()) {
            return refused("Stop mode during an ADC conversion or calibration");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().release(self.gate);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
