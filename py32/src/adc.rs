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
//! description. A conversion of it that ends its sampling within the longest
//! that the reference takes to start, tstart_VREFINT, 15 µs by DS table 5-28,
//! is a finding, as is one that takes less than the 20 µs that AN1065 section
//! 4.3 asks for.
//!
//! Channel 11 is the temperature sensor, which puts out V30 at 30 °C and
//! Avg_Slope more for each degree above, parameters of the chip's description
//! from DS table 5-27. The test gives the temperature, as
//! [`Config::temperature`](crate::Config::temperature), and the sensor is read
//! as its sampling ends. A conversion of it that samples for less than tS_temp,
//! or ends its sampling within the longest that the sensor takes to start,
//! tSTART(TS), 120 µs by DS table 5-27, is a finding. Puya's HAL waits only 10
//! µs after it sets TSEN.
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
//! `HAL_ADC_Calibration_Start` of Puya's HAL 1.5.0 uses four registers and a
//! bit that the manual lacks. It calibrates five times and reads two factors
//! after each, at 0x48 and 0x4C. It writes the median of the first to 0x50 and
//! the second to 0x54, and sets bit 15 of ADC_CCSR. That is CALSET, "set
//! calibration factor", in the block diagram of section 14.3.1. Here both
//! factors are 0, as the ADC has no offset. Reading one before a calibration is
//! a fault, and so are writing another value and setting CALSET before both are
//! written.
// TODO: measure on hardware what the factors are and how each changes a result.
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
//! RCC may stop the ADC's clock. With ADSTART set, or in a calibration, that is
//! a finding. The ADC on PCLK then stands still until the clock is back, and
//! goes on where it was. It misses a hardware trigger that comes and goes
//! meanwhile. A fault: with ADEN set on the HSI, of which no document says
//! whether ADCEN stops it too, and a busy ADC with an APB prescaler above 1, as
//! PCLK need not have an edge where the ADC goes on.
//!
//! Not modelled, and a fault: channel 4 of TIM1 as the hardware trigger
//! (TIM1_CC4), and the temperature sensor without a temperature for it to
//! measure.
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
//!
//! The PY32F002B's ADC ([`f002b_add`]) differs in what follows. By the
//! PY32F002B Reference Manual V1.0 chapter 13 and the PY32F002B Datasheet V1.8
//! section 5.3.13:
//!
//! - The temperature sensor is channel 8 and VREFINT channel 9, and both are
//!   sampled for at least tS_setup and tsamp_int, 20 µs. The other channels are
//!   on other pins.
//! - VREFBUF, a reference of 1.5 V, 2.048 V or 2.5 V as `Vrefbuff_sel` selects,
//!   takes VCC's place as what the full scale is while ADC_CR has it on. A
//!   conversion that ends its sampling within the longest that it takes to
//!   start, tstart_VREFBUF, 15 µs, is a finding. VREFBUF starts again as its
//!   voltage changes. A VCC no higher than it is a fault. The signal
//!   `<name>_VREFBUF` says that it is on, for the comparators.
//! - ADDIS clears ADEN, before a conversion has.
//! - A calibration sets OFFSUC and CALSUC if it succeeds.
//! - AN1065 is not about this chip, so what that alone says fails works.
//! - The words of the factory are elsewhere: see [`calibration_f002b`].
//!
//! The manual reserves every `Vrefbuff_sel` but 00, for 1.5 V. The datasheet
//! has the other voltages, and Puya's LL driver selects them as the PY32F002B-C
//! does, so the model has them. CALSET and CALBYP, whose registers the manual
//! does not have, are a fault.
//!
//! The PY32F002B-C's ADC ([`f002b_c_add`]) is that one but for this. By the
//! PY32F002B-C Reference Manual V1.0 chapter 13 and the PY32F002B-C Datasheet
//! V1.1 section 5.3.13:
//!
//! - Channel 10 is a third of VCC, which nothing switches on or off.
//! - On VREFBUF the ADC's clock is 0.375 to 0.75 MHz.
//! - CALBYP is set by writing 1, and cleared as a calibration or a conversion
//!   starts. It changes no result, as the model's ADC has no offset.
//! - The words of the factory have the temperature sensor's too: see
//!   [`calibration_f002b_c`].
//!
//! The PY32L020's ADC ([`l020_add`]) is the PY32F002B-C's without the third of
//! VCC (PY32L020 Reference Manual V1.3 section 13.4.8). Its datasheet gives no
//! range of its own for the clock on VREFBUF (PY32L020 Datasheet V2.0 table
//! 5-23).
//!
//! Signals named `<name>_VREFEN` and `<name>_VREFBUF_SEL0` and `1` have those
//! bits for the comparators, as `<name>_TSEN` has TSEN on every chip.
//!
//! The PY32F031's ADC ([`f031_add`]) is the PY32F002B-C's but for this. By the
//! PY32F031 Reference Manual V0.6 chapter 14 and the PY32F031 Datasheet V1.1
//! tables 5-26 and 5-32 to 5-35:
//!
//! - Channels 0 to 9 are on the PY32F030's pins, 10 is the temperature sensor,
//!   11 VREFINT, 12 a third of VCC, and 13 and 14 the outputs of the
//!   operational amplifiers (see [`crate::opa`]). Those inside the chip are
//!   sampled for at least 20 µs.
//! - ADC_CHSELR selects places of a sequence and not channels. ADC_SEQR0 and
//!   ADC_SEQR1 have the channel of each place, and the sequence goes over the
//!   places (section 14.3.6).
//! - Each channel has its own sampling time, in ADC_SMPR0 and ADC_SMPR1, of
//!   which the one of 71.5 cycles is 134.5.
//! - AWDCH is the number of the channel less 1 (section 14.11.4), so channel 0
//!   has no watchdog of its own.
//! - One bit of ADC_CCR, TSVREFINTEN, switches the sensor and VREFINT on.
//! - VREFBUF is 1.024 V, 1.5 V, 2.048 V or 2.5 V. No document says how long it
//!   takes to start, so none of the ADC's findings is about that.
//! - The hardware triggers are TRGO of TIM1 and of TIM2.
//! - The ADC's clock is 0.8 to 16 MHz, or to 8 MHz with VCC below 2.3 V. On the
//!   HSI, more than half of PCLK is a finding (section 14.11.5).
//! - With WAIT, a read of ADC_DR in the cycle of the ADC's clock after EOC is a
//!   finding (section 14.7.1).
//! - Clearing CONT with ADEN set fails, by Puya's application note AN1038 V1.6
//!   section 7.1.
//!
//! EXTI's line 11 as the trigger, MSBSEL, and CALSET, whose data has no
//! register in the manual, are a fault.
// Sections 14.3.6 and 14.11.6 of the PY32F031's manual do not agree on SMPx:
// the table of the first has it by the place in the sequence, and the second by
// the channel, as Puya's HAL and LL drivers do. TODO: check on hardware.
// TODO: check on hardware on the PY32F002B-C: whether VREFBUF needs VREFEN for
// the ADC too, as section 14.3.8 of the manual has it for the comparators, how
// long it takes to change its voltage, and how far below VCC it has to be.
// TODO: check on hardware: that VREFBUF is the reference whenever it is on, and
// that `Vrefbuff_sel` works on the PY32F002B.
// Section 13.10.3 of the manual says only that the bit enables it, and section
// 2.9 of the datasheet that the reference is "VREFBUF or VCC". And whether the
// limits of the ADC's clock are lower on it. Table 5-22 has them for VCC alone.

use std::ops::RangeInclusive;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Measured, Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_stm32::dmamux::ready_of;
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::timer::trigger_output_of;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, Voltages,
};

use crate::limits;
use crate::opa::output_of;
use crate::rcc::HSI;

/// The electrical characteristics of the model's driver on a net inside the
/// chip, which nothing outside it loads.
pub(crate) const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod f032;
pub mod f040;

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
    /// The factors that a calibration found.
    pub const FOUND: [u32; 2] = [0x48, 0x4C];
    /// The factors that CALSET has the ADC use.
    pub const FACTORS: [u32; 2] = [0x50, 0x54];
    pub const CCR: u32 = 0x308;

    // The PY32F031's: PY32F031 Reference Manual V0.6 sections 14.11.6 to
    // 14.11.11.
    pub const F031_SMPR: [u32; 2] = [0x14, 0x18];
    pub const F031_CHSELR: u32 = 0x24;
    pub const F031_SEQR: [u32; 2] = [0x28, 0x2C];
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
/// On the PY32F002B only, as VREFBUF_EN and VREFBUF_SEL are.
pub const ADDIS: u32 = 1 << 1;
pub const ADSTART: u32 = 1 << 2;
/// On the PY32F031 only.
pub const MSBSEL: u32 = 1 << 3;
pub const ADSTP: u32 = 1 << 4;
/// `Vref_buffere`.
pub const VREFBUF_EN: u32 = 1 << 5;
/// `Vrefbuff_sel`.
pub const VREFBUF_SEL: u32 = 0b11 << 6;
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
/// On the PY32F031, as the next is.
pub const EXTSEL_TIM2_TRGO: u32 = 0b010 << 6;
pub const EXTSEL_EXTI11: u32 = 0b111 << 6;
pub const EXTEN: u32 = 0b11 << 10;
#[cfg(test)]
pub const EXTEN_RISING: u32 = 0b01 << 10;
#[cfg(test)]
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

// ADC_CCSR, section 14.10.10.
pub const CALSEL: u32 = 1 << 11;
pub const CALSMP: u32 = 0b11 << 12;
pub const CALFAIL: u32 = 1 << 30;
/// The PY32F002B has these in place of CALFAIL.
pub const OFFSUC: u32 = 1 << 29;
pub const CALSUC: u32 = 1 << 30;
/// On the PY32F002B-C, and refused on the PY32F002B.
pub const CALBYP: u32 = 1 << 14;
pub const CALSET: u32 = 1 << 15;
pub const CALON: u32 = 1 << 31;

// ADC_CCR, section 14.10.11.
pub const VREFEN: u32 = 1 << 22;
pub const TSEN: u32 = 1 << 23;
/// On the PY32F031, for both.
pub const TSVREFINTEN: u32 = 1 << 23;

/// Half cycles of the ADC's clock in the sampling time that SMP selects.
/// Section 14.10.6.
const SAMPLING: [u64; 8] = [7, 11, 15, 27, 57, 83, 143, 479];
/// PY32F031 Reference Manual V0.6 section 14.11.6.
const F031_SAMPLING: [u64; 8] = [7, 11, 15, 27, 57, 83, 269, 479];

/// Half cycles of the ADC's clock in the conversion after the sampling, by
/// RESSEL. Section 14.4.1.
const CONVERTING: [u64; 4] = [25, 21, 17, 13];

/// Half cycles of the ADC's clock that the ADC takes to start after ADEN.
/// Figure 14-2: "8T Setup".
const SET_UP: u64 = 16;

/// Half cycles of the ADC's clock that a calibration takes. The model's choice,
/// as no document has it.
const CALIBRATION: u64 = 200;

/// The same on the PY32F002B, whose datasheet gives 70 to 119 cycles in table
/// 5-22: at most.
// TODO: measure on hardware how that depends on CALSMP and CALSEL.
const F002B_CALIBRATION: u64 = 238;

/// Half cycles of the ADC's clock after a calibration in which ADEN cannot be
/// set. Section 14.3.3.
const AFTER_CALIBRATION: u64 = 8;

/// The least time that a conversion of VREFINT may take. AN1065 section 4.3.
/// An application note's advice to firmware, which no datasheet gives as a
/// parameter of the chip.
const VREFINT_CONVERSION: Time = Time::from_us(20);

/// TJ of the x7 parts. DS table 5-4. The x6 parts end at 90 °C.
pub(crate) const JUNCTION: RangeInclusive<f64> = -40.0..=110.0;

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

/// The PY32F002B-C's: VREFINT, VREFBUF at each voltage, TS_CAL1 and TS_CAL2.
/// See [`calibration_f002b_c`].
pub const F002B_C_FACTORY: [(u32, u32); 6] = [
    (F002B_VREFINT_CAL, 0x1200_0000),
    (F002B_VREFBUF_CAL, 0x1500_0000),
    (F002B_VREFBUF_CAL + 4, 0x2048_0000),
    (F002B_VREFBUF_CAL + 8, 0x2500_0000),
    (F002B_C_TS_CAL1, 943),
    (F002B_C_TS_CAL2, 1114),
];
const F002B_C_TS_CAL1: u32 = 0x1FFF_0114;
const F002B_C_TS_CAL2: u32 = 0x1FFF_0118;

/// The PY32F002B's: VREFINT, and VREFBUF at each voltage. See
/// [`calibration_f002b`].
pub const F002B_FACTORY: [(u32, u32); 4] =
    [F002B_C_FACTORY[0], F002B_C_FACTORY[1], F002B_C_FACTORY[2], F002B_C_FACTORY[3]];
const F002B_VREFINT_CAL: u32 = 0x1FFF_0020;
const F002B_VREFBUF_CAL: u32 = 0x1FFF_002C;

/// What the ADCs of the chips differ in.
#[derive(Debug)]
struct Traits {
    /// The pins of the first channels.
    pins: &'static [(char, usize)],
    /// The channels of the temperature sensor and of VREFINT.
    temperature: usize,
    vrefint: usize,
    /// The channel of a third of VCC.
    supply: Option<usize>,
    /// The channel of the first of two operational amplifiers.
    amplifiers: Option<usize>,
    /// ADC_CHSELR selects places in a sequence, whose channels ADC_SEQR0 and
    /// ADC_SEQR1 have. The other registers of [`F031_REGISTERS`] come with
    /// that.
    sequenced: bool,
    /// Half cycles of the ADC's clock in the sampling times.
    sampling: [u64; 8],
    /// The timer with the second hardware trigger, and its EXTSEL.
    second_trigger: (&'static str, u32),
    /// Bits of ADC_CHSELR that are there but do nothing.
    idle_channels: u32,
    /// The parameter with the least sampling time of the temperature sensor.
    ts_temp: &'static str,
    /// The least frequency of the ADC's clock, in Hz, and the highest with VCC
    /// below 2.3 V and from there on.
    slowest: u64,
    fastest: [u64; 2],
    /// Half cycles of the ADC's clock that a calibration takes.
    calibration: u64,
    /// What AN1065 says holds.
    an1065: bool,
    /// CONT cannot be cleared with ADEN set.
    keeps_cont: bool,
    /// The parameters with the voltages of VREFBUF, by `Vrefbuff_sel`. A chip
    /// with any has ADDIS, OFFSUC and CALSUC too.
    vrefbuf: &'static [&'static str],
    /// The range of the ADC's clock on VREFBUF, in Hz, if it has its own.
    on_vrefbuf: Option<RangeInclusive<u64>>,
    /// The parameter with the start-up time of VREFBUF, if a document gives it.
    vrefbuf_start: Option<&'static str>,
    /// Whether ADC_CCSR has CALBYP.
    has_calbyp: bool,
}

/// DS table 3-2 has the pins, and sections 14.3.6 and 14.10.8 the channels.
const F030: Traits = Traits {
    pins: &[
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
    ],
    temperature: 11,
    vrefint: 12,
    supply: None,
    amplifiers: None,
    sequenced: false,
    sampling: SAMPLING,
    second_trigger: ("TIM3", EXTSEL_TIM3_TRGO),
    idle_channels: 0,
    ts_temp: "tS_temp",
    slowest: 1_000_000,
    fastest: [6_000_000, 12_000_000],
    calibration: CALIBRATION,
    an1065: true,
    keeps_cont: true,
    vrefbuf: &[],
    vrefbuf_start: None,
    on_vrefbuf: None,
    has_calbyp: false,
};

/// PY32F002B Datasheet V1.8 table 3-2 has the pins, and table 5-22 the clock.
/// Its Reference Manual V1.0 has the channels in sections 13.3.6 and 13.10.8.
const F002B: Traits = Traits {
    pins: &[('B', 1), ('A', 3), ('A', 4), ('A', 6), ('A', 7), ('C', 0), ('B', 6), ('B', 0)],
    temperature: 8,
    vrefint: 9,
    supply: None,
    amplifiers: None,
    sequenced: false,
    sampling: SAMPLING,
    second_trigger: F030.second_trigger,
    idle_channels: 0xF << 10,
    ts_temp: "tS_setup",
    slowest: 800_000,
    fastest: F030.fastest,
    calibration: F002B_CALIBRATION,
    an1065: false,
    keeps_cont: false,
    vrefbuf: &["VREF15", "VREF20", "VREF25"],
    vrefbuf_start: Some("tstart_VREFBUF"),
    on_vrefbuf: None,
    has_calbyp: false,
};

/// PY32F002B-C Datasheet V1.1 table 5-23 has the clock, and PY32F002B-C
/// Reference Manual V1.0 sections 13.4.3 and 13.4.8 the voltages and channels.
const F002B_C: Traits = Traits {
    supply: Some(10),
    idle_channels: 0,
    on_vrefbuf: Some(375_000..=750_000),
    has_calbyp: true,
    ..F002B
};

/// PY32L020 Reference Manual V1.3 section 13.4.8 and PY32L020 Datasheet V2.0
/// table 5-23.
const L020: Traits = Traits { supply: None, on_vrefbuf: None, ..F002B_C };

/// PY32F031 Reference Manual V0.6 sections 14.3.6 and 14.11, and PY32F031
/// Datasheet V1.1 table 5-26. The latter gives a calibration 70 to 119 cycles.
const F031: Traits = Traits {
    pins: F030.pins,
    temperature: 10,
    vrefint: 11,
    supply: Some(12),
    amplifiers: Some(13),
    sequenced: true,
    sampling: F031_SAMPLING,
    second_trigger: ("TIM2", EXTSEL_TIM2_TRGO),
    ts_temp: "tS_temp",
    fastest: [8_000_000, 16_000_000],
    keeps_cont: true,
    vrefbuf: &["VREF10", "VREF15", "VREF20", "VREF25"],
    vrefbuf_start: None,
    on_vrefbuf: None,
    ..F002B_C
};

impl Traits {
    /// The channels, as bits of ADC_CHSELR, which on the PY32F031 are as many
    /// places in the sequence.
    fn channels(&self) -> u32 {
        if self.sequenced {
            return 0x7FFF;
        }
        let supply = self.supply.map_or(0, |channel| 1 << channel);
        ((1 << self.pins.len()) - 1) | 1 << self.temperature | 1 << self.vrefint | supply
    }

    fn has_vrefbuf(&self) -> bool {
        !self.vrefbuf.is_empty()
    }

    /// The flags of ADC_CCSR that say how a calibration went.
    fn outcomes(&self) -> u32 {
        if self.has_vrefbuf() { CALSUC | OFFSUC } else { CALFAIL }
    }
}

/// The temperature sensor of a chip.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sensor {
    /// V30, in volts.
    v30: f64,
    /// Avg_Slope, in volts for each degree.
    slope: f64,
}

impl Sensor {
    pub fn new(voltages: &Voltages) -> Sensor {
        let volts = |symbol| voltages.get(symbol).expect("the chip has a sensor").as_volts();
        Sensor { v30: volts("V30"), slope: volts("Avg_Slope") }
    }

    /// Its voltage at a temperature in °C.
    pub fn volts(self, celsius: f64) -> f64 {
        self.v30 + self.slope * (celsius - 30.0)
    }
}

/// What production measures of a chip with the parameters `voltages`, as the
/// words of [`FACTORY`] have it.
///
/// TS_CAL1 and TS_CAL2 are the ADC's results for the temperature sensor at 30
/// °C and 85 °C (section 4.5.2). Puya's LL driver has them measured with VCC at
/// 3.3 V. On the x7 parts of the PY32F003, for up to 105 °C, TS_CAL2 is at 105
/// °C, by section 14.8 of its Reference Manual V1.5. PY32F031 Reference Manual
/// V0.6 table 4-4 has the word for "85 °C, 105 °C", so the same is taken for
/// its x7 parts.
///
/// The upper half of the word at 0x1FFF_0E20 has VREFINT in millivolts as four
/// BCD digits, and the lower half its complement (AN1065 V1.6 section 4.3 and
/// appendix 2).
// TODO: check on hardware whether TS_CAL2 of the PY32F030's x7 parts is at 105
// °C too. The PY32F030 Reference Manual V1.6 and the LL driver know only 85 °C.
pub fn calibration(chip: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    let sensor = Sensor::new(voltages);
    let is_105 = matches!(&chip.chip[..], "PY32F003" | "PY32F031") && is_x7(&chip.name);
    let high = if is_105 { 105.0 } else { 85.0 };
    let result = |celsius| u32::from(code(sensor.volts(celsius), 3.3));
    let bcd = millivolts_in_bcd(voltages, "VREFINT");
    vec![
        (TS_CAL1, result(30.0)),
        (TS_CAL2, result(high)),
        (VREFINT_CAL, bcd << 16 | (!bcd & 0xFFFF)),
    ]
}

/// The same of a PY32F002B, as the words of [`F002B_FACTORY`] have it.
///
/// They have VREFINT, and VREFBUF at 1.5 V, 2.048 V and 2.5 V, in millivolts as
/// four BCD digits in the upper half (PY32F002B Reference Manual V1.0 table
/// 4-4, and the notes under table 5-28 of its Datasheet V1.8, which alone has
/// the last two).
///
/// Section 13.8 of the manual has the temperature sensor's at 0x1FFF_0F14 and
/// 0x1FFF_0F18, as on the PY32F030, but table 3-2 has nothing there. The model
/// has them nowhere, so reading them is a fault.
// TODO: check on hardware where those are, and what the lower halves hold,
// which are 0 here. Table 4-4 does not say. The trim of VREFBUF at 0x1FFF_014C
// is a fault too, as section 13.10.3 does not have the bits of ADC_CR that it
// is for.
pub fn calibration_f002b(_: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    references(voltages).to_vec()
}

/// The words with VREFINT and with VREFBUF at each voltage.
fn references(voltages: &Voltages) -> [(u32, u32); 4] {
    let words = [("VREFINT", 0), ("VREF15", 1), ("VREF20", 2), ("VREF25", 3)];
    words.map(|(symbol, index)| (F002B_FACTORY[index].0, millivolts_in_bcd(voltages, symbol) << 16))
}

/// The same of a PY32F002B-C, as the words of [`F002B_C_FACTORY`] have it.
///
/// Sections 4.3 and 13.3.22 of the PY32F002B-C Reference Manual V1.0 have
/// TS_CAL1, at 30 °C, and TS_CAL2, at 85 °C or on the x7 parts at 105 °C.
///
/// The PY32L020's are the same. PY32L020 Reference Manual V1.3 table 4-5 has
/// the two words of VREFBUF at 2.048 V and 2.5 V as reserved, but its section
/// 13.4.3 and the notes under table 5-29 of its Datasheet V2.0 have them.
// TODO: check on hardware at which VCC they are measured. No document says. The
// model takes 3.3 V, as on the PY32F030.
pub fn calibration_f002b_c(chip: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    let sensor = Sensor::new(voltages);
    let high = if is_x7(&chip.name) { 105.0 } else { 85.0 };
    let result = |celsius| u32::from(code(sensor.volts(celsius), 3.3));
    let mut words = vec![(F002B_C_TS_CAL1, result(30.0)), (F002B_C_TS_CAL2, result(high))];
    words.extend(references(voltages));
    words
}

/// The voltage `symbol` in millivolts, as four BCD digits.
fn millivolts_in_bcd(voltages: &Voltages, symbol: &str) -> u32 {
    let microvolts = voltages.get(symbol).expect("the chip has the reference").as_uv();
    let digits = format!("{:04}", (microvolts + 500) / 1000);
    u32::from_str_radix(&digits, 16).expect("digits")
}

/// Whether the part `name` is one for up to 105 °C, such as the PY32F003F68P7-E
/// (DS chapter 7).
fn is_x7(name: &str) -> bool {
    name.split('-').next().is_some_and(|name| name.ends_with('7'))
}

/// The ADC's 12-bit result for `volts` on the reference `full`. Section 14.8.
fn code(volts: f64, full: f64) -> u16 {
    (FULL_SCALE * volts / full).round().clamp(0.0, FULL_SCALE) as u16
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

/// Those of the PY32F031: PY32F031 Reference Manual V0.6 section 14.11.
pub const F031_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "SMPR0", offset: reg::F031_SMPR[0], reset: Some(0) },
    ModelledRegister { name: "SMPR1", offset: reg::F031_SMPR[1], reset: Some(0) },
    ModelledRegister { name: "TR", offset: reg::TR, reset: Some(TR_RESET) },
    ModelledRegister { name: "CHSELR", offset: reg::F031_CHSELR, reset: Some(0) },
    ModelledRegister { name: "SEQR0", offset: reg::F031_SEQR[0], reset: Some(0) },
    ModelledRegister { name: "SEQR1", offset: reg::F031_SEQR[1], reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CCSR", offset: reg::CCSR, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
];

/// Add the ADC, with its DMA request `<name>_DMA`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F030, description, chip, cx);
}

/// Add the PY32F002B's ADC, with its signal `<name>_VREFBUF`.
pub fn f002b_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F002B, description, chip, cx);
}

/// Add the PY32F002B-C's ADC, with its signals `<name>_VREFBUF`,
/// `<name>_VREFBUF_SEL0`, `<name>_VREFBUF_SEL1` and `<name>_VREFEN`.
pub fn f002b_c_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F002B_C, description, chip, cx);
}

/// Add the PY32L020's ADC, with the same signals.
pub fn l020_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&L020, description, chip, cx);
}

/// Add the PY32F031's ADC, with the signals of [`f002b_c_add`].
pub fn f031_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F031, description, chip, cx);
}

fn add_with(
    traits: &'static Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the ADC has one interrupt") };
    let signal = format!("{name}_DMA");
    let request = cx.signal(&signal);
    let watchdog = cx.signal(&format!("{name}_AWD_OUT"));
    let trigger = |timer| {
        let there = chip.peripherals.iter().any(|peripheral| peripheral.name == timer);
        there.then(|| cx.signal(&trigger_output_of(timer)))
    };
    let triggers = ["TIM1", traits.second_trigger.0].map(trigger);
    let vrefbuf = traits.has_vrefbuf().then(|| {
        let mut driver = |signal| {
            let net = cx.signal(&format!("{name}_{signal}"));
            cx.sim.driver_add(net, INTERNAL)
        };
        let [on, vrefen] = ["VREFBUF", "VREFEN"].map(&mut driver);
        let select = ["VREFBUF_SEL0", "VREFBUF_SEL1"].map(driver);
        let volts = |symbol: &&str| cx.voltages.get(*symbol).expect("the chip has it").as_volts();
        Vrefbuf { on, select, vrefen, volts: traits.vrefbuf.iter().map(volts).collect() }
    });
    let wiring = Wiring {
        vrefbuf,
        request: cx.sim.driver_add(request, INTERNAL),
        watchdog: cx.sim.driver_add(watchdog, INTERNAL),
        sensor_on: {
            let net = cx.signal(&format!("{name}_TSEN"));
            cx.sim.driver_add(net, INTERNAL)
        },
        ready: cx.signal(&ready_of(&signal)),
        triggers,
        amplifiers: traits
            .amplifiers
            .map(|_| [0, 1].map(|which| cx.signal(&output_of("OPA", which)))),
        rails: cx.sim.rails(cx.sim.component()),
        vrefint: cx.voltages.get("VREFINT").expect("the chip has a VREFINT").as_volts(),
        sensor: Sensor::new(&cx.voltages),
        ts_temp: limits::least(chip, traits.ts_temp),
        internal_sampling: (!traits.an1065).then(|| limits::least(chip, "tsamp_int")),
        vrefint_start: limits::longest(chip, "tstart_VREFINT"),
        sensor_start: limits::longest(chip, "tSTART(TS)"),
        vrefbuf_start: traits
            .vrefbuf_start
            .map_or(Time::ZERO, |symbol| limits::longest(chip, symbol)),
        temperature: cx.temperature.clone(),
    };
    let regs = Regs::new(traits, description, cx.gate(name), irq, wiring);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// The reference VREFBUF of a chip.
#[derive(Debug)]
struct Vrefbuf {
    /// What says that it is on, how `Vrefbuff_sel` is, and that VREFEN is set.
    on: DriverId,
    select: [DriverId; 2],
    vrefen: DriverId,
    /// Its voltages, in volts, by `Vrefbuff_sel`.
    volts: Vec<f64>,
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
    /// TRGO of TIM1 and of the timer of [`Traits::second_trigger`], on a chip
    /// with them.
    triggers: [Option<NetId>; 2],
    /// The outputs of the operational amplifiers, if they are channels.
    amplifiers: Option<[NetId; 2]>,
    rails: Option<Rails>,
    /// This chip's internal reference, in volts.
    vrefint: f64,
    vrefbuf: Option<Vrefbuf>,
    /// The driver of `<name>_TSEN`, which has TSEN for the comparators.
    sensor_on: DriverId,
    sensor: Sensor,
    /// The least sampling time of the sensor.
    ts_temp: Time,
    /// tsamp_int, the least sampling time of an internal channel, on a chip
    /// that gives one.
    internal_sampling: Option<Time>,
    /// The longest start-up times, which a conversion has to wait for: of
    /// VREFINT, tstart_VREFINT, of the temperature sensor, tSTART(TS), and of
    /// VREFBUF, tstart_VREFBUF, on a chip with it.
    vrefint_start: Time,
    sensor_start: Time,
    vrefbuf_start: Time,
    /// The temperature of the die, in °C, if the test gives it.
    temperature: Option<Measured<f64>>,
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
    converting: u64,
}

impl<'a> Run<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        cx.access(|regs, bus| Run {
            cx,
            starts: regs.starts,
            clock: regs.clock(bus),
            converting: CONVERTING[regs.resolution()],
        })
    }

    /// Whether ADSTART is still set, as when the run began.
    fn check(&self) -> Result<(), Broken> {
        let going = self.cx.regs(|regs| regs.adstart && regs.starts == self.starts);
        if going { Ok(()) } else { Err(Broken::Stopped) }
    }

    /// Fail once the DMA has done its last transfer, in one-shot mode.
    fn dma_check(&self) -> Result<(), Broken> {
        let served = self.cx.level(self.cx.regs(|regs| regs.wiring.ready)) == Level::High;
        let done = self.cx.regs(|regs| regs.dma_done(served));
        if done { Err(Broken::DmaDone) } else { Ok(()) }
    }

    /// Wait until `cycle`, or for ever.
    async fn until(&self, cycle: u64) -> Result<(), Broken> {
        let ready = self.cx.regs(|regs| regs.wiring.ready);
        loop {
            self.check()?;
            self.dma_check()?;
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
            self.dma_check()?;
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
            let (place, channel) = self.cx.regs(|regs| regs.upcoming());
            let sampling = self.cx.regs(|regs| regs.sampling(channel));
            halves += sampling;
            self.until(from + self.clock.cycles(halves)).await?;
            let took = (sampling, self.converting);
            let code = self.access(|regs, bus| regs.sample(channel, took, bus));
            halves += self.converting;
            self.until(from + self.clock.cycles(halves)).await?;
            let ended =
                self.access(|regs, bus| Ok(regs.done((place, channel), code.flatten(), bus)));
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
            regs.outputs_drive(bus);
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
    traits: &'static Traits,
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Arc<Wiring>,
    isr: u32,
    ier: u32,
    aden: bool,
    adstart: bool,
    /// VREFBUF_EN in ADC_CR, and since when it is set, with VREFBUF_SEL as it
    /// is.
    vrefbuf_since: Option<Time>,
    /// VREFBUF_SEL in ADC_CR.
    vrefbuf_sel: usize,
    cfgr1: u32,
    cfgr2: u32,
    /// ADC_SMPR, or ADC_SMPR0 and ADC_SMPR1.
    smpr: [u32; 2],
    tr: u32,
    chselr: u32,
    /// ADC_SEQR0 and ADC_SEQR1.
    seqr: [u32; 2],
    /// When EOC last rose.
    converted_at: u64,
    /// ADC_DR, if it holds a defined value.
    dr: Option<u16>,
    ccsr: u32,
    /// Whether a calibration has found factors.
    found: bool,
    /// Which of [`reg::FACTORS`] have been written.
    factors: [bool; 2],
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
    /// The channel to convert next, inside a sequence, or on the PY32F031 the
    /// place of it.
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

pub(crate) fn drive(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Report a conversion that is over too soon to be accurate.
fn hasty(by: &'static str, cx: &mut BusCx) {
    let (kind, time) = (FindingKind::SetupTime, cx.time());
    cx.report(Finding { kind, net: None, time, by, component: () });
}

impl Regs {
    fn new(
        traits: &'static Traits,
        description: &PeripheralDescription,
        gate: Gate,
        irq: u32,
        wiring: Wiring,
    ) -> Self {
        Regs {
            traits,
            base: description.base,
            names: Names::new(description),
            gate,
            irq,
            wiring: Arc::new(wiring),
            isr: 0,
            ier: 0,
            aden: false,
            adstart: false,
            vrefbuf_since: None,
            vrefbuf_sel: 0,
            cfgr1: 0,
            cfgr2: 0,
            smpr: [0; 2],
            tr: TR_RESET,
            chselr: 0,
            seqr: [0; 2],
            converted_at: 0,
            dr: Some(0),
            ccsr: 0,
            found: false,
            factors: [false; 2],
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

    /// The voltage of the full scale, with VCC at `vcc`: VREFBUF if it is on.
    fn full_scale(&self, vcc: f64, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let (Some(since), Some(vrefbuf)) = (self.vrefbuf_since, &self.wiring.vrefbuf) else {
            return Ok(vcc);
        };
        let volts = vrefbuf.volts[self.vrefbuf_sel];
        if volts >= vcc {
            return undefined("an ADC conversion on VREFBUF with VCC no higher than it");
        }
        if cx.time() < since + self.wiring.vrefbuf_start {
            hasty("an ADC conversion within tstart_VREFBUF of VREFBUF's start", cx);
        }
        Ok(volts)
    }

    /// Hold PCLK while the ADC is on or calibrates.
    fn hold(&self, on: bool, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().clocks.pclk_hold(on);
    }

    /// Tell the gate what closing it does to the ADC from now on.
    fn tell_gate(&self, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        let hold = if self.aden && self.cfgr2 & CKMODE_HSI != 0 {
            Hold::Unstoppable("stopping the clock of an ADC that is on, on the HSI")
        } else if !self.adstart && self.calibrating.is_none() {
            Hold::Idle
        } else if shared.clocks.apb_divider() > 1 {
            Hold::Unstoppable("stopping the clock of a busy ADC with an APB prescaler above 1")
        } else {
            Hold::Working("an ADC")
        };
        shared.gates.hold_set(self.gate, hold);
    }

    // ---- conversions ----

    /// Whether the next conversion waits for ADC_DR to be read (section
    /// 14.6.1).
    fn waits(&self) -> bool {
        self.adstart && self.cfgr1 & WAIT != 0 && self.isr & EOC != 0
    }

    /// The channels that ADC_CHSELR selects, or on the PY32F031 the places.
    fn channels(&self) -> u32 {
        self.chselr & self.traits.channels()
    }

    /// The channel after `after` in the sequence, or its first.
    fn following(&self, after: Option<usize>) -> Option<usize> {
        let selected = |channel: &usize| self.channels() >> channel & 1 != 0;
        let mut channels = 0..32;
        if self.cfgr1 & SCANDIR != 0 {
            channels
                .rfind(|channel| selected(channel) && after.is_none_or(|after| *channel < after))
        } else {
            channels.find(|channel| selected(channel) && after.is_none_or(|after| *channel > after))
        }
    }

    /// What to convert now: the bit of ADC_CHSELR, and the channel.
    fn upcoming(&self) -> (usize, usize) {
        let place = self.next.or_else(|| self.following(None)).expect("ADSTART needs a channel");
        let sequenced = || (self.seqr[place / 8] >> (4 * (place % 8)) & 0xF) as usize;
        (place, if self.traits.sequenced { sequenced() } else { place })
    }

    /// Half cycles of the ADC's clock in the sampling of `channel`.
    fn sampling(&self, channel: usize) -> u64 {
        let smp = if self.traits.sequenced {
            self.smpr[channel / 10] >> (3 * (channel % 10))
        } else {
            self.smpr[0]
        };
        self.traits.sampling[(smp & SMP) as usize]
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
    fn pins_check(&self, vcc: f64, cx: &BusCx) -> Result<(), PeripheralFault> {
        let volts = |channel| {
            let rails = self.wiring.rails?;
            cx.nets.voltage(self.net(channel, cx), rails.gnd)
        };
        if (0..self.traits.pins.len()).filter_map(volts).any(|volts| volts > vcc + 0.3) {
            return undefined("an ADC conversion with an ADC pin at more than VCC + 0.3 V");
        }
        Ok(())
    }

    /// The net of a channel that is on a pin.
    fn net(&self, channel: usize, cx: &BusCx) -> NetId {
        let (port, pin) = self.traits.pins[channel];
        cx.shared::<Shared>().inputs[&port].pads[pin].net
    }

    /// The voltage of the net that a channel is on, if it is known.
    fn voltage(&self, net: NetId, cx: &mut BusCx) -> Option<f64> {
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(net, rails.gnd));
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// VREFINT, in a conversion of `sampling` and `converting` half cycles of
    /// the ADC's clock.
    fn reference(
        &self,
        (sampling, converting): (u64, u64),
        cx: &mut BusCx,
    ) -> Result<f64, PeripheralFault> {
        let Some(since) = self.vrefint_since else {
            return undefined("a conversion of VREFINT, which ADC_CCR has off");
        };
        if self.traits.an1065 {
            if self.lasting(sampling + converting, cx) < VREFINT_CONVERSION {
                hasty("an ADC conversion of VREFINT in less than 20 us", cx);
            }
        } else if self.is_short(sampling, cx) {
            hasty("an ADC sample of VREFINT shorter than tsamp_int", cx);
        }
        if cx.time() < since + self.wiring.vrefint_start {
            hasty("an ADC conversion of VREFINT within tstart_VREFINT of its start", cx);
        }
        Ok(self.wiring.vrefint)
    }

    /// A third of VCC, sampled for `halves` half cycles of the ADC's clock.
    fn supply(&self, vcc: f64, halves: u64, cx: &mut BusCx) -> f64 {
        if self.is_short(halves, cx) {
            hasty("an ADC sample of VCC / 3 shorter than tsamp_int", cx);
        }
        vcc / 3.0
    }

    /// The voltage of the temperature sensor, sampled for `halves` half cycles
    /// of the ADC's clock.
    fn sensor(&self, halves: u64, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let Some(since) = self.sensor_since else {
            return undefined("a conversion of the temperature sensor, which ADC_CCR has off");
        };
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
        if self.lasting(halves, cx) < self.wiring.ts_temp {
            hasty("an ADC sample of the temperature sensor shorter than its least", cx);
        }
        if cx.time() < since + self.wiring.sensor_start {
            hasty("an ADC conversion of the temperature sensor within tSTART(TS) of its start", cx);
        }
        Ok(self.wiring.sensor.volts(celsius))
    }

    /// Whether `halves` half cycles of the ADC's clock are shorter than
    /// tsamp_int.
    fn is_short(&self, halves: u64, cx: &BusCx) -> bool {
        self.wiring.internal_sampling.is_some_and(|least| self.lasting(halves, cx) < least)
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
        self.pins_check(vcc, cx)?;
        let volts = if channel == self.traits.vrefint {
            Some(self.reference((sampling, converting), cx)?)
        } else if channel == self.traits.temperature {
            Some(self.sensor(sampling, cx)?)
        } else if Some(channel) == self.traits.supply {
            Some(self.supply(vcc, sampling, cx))
        } else if let Some(first) = self.traits.amplifiers.filter(|&first| channel >= first) {
            if self.is_short(sampling, cx) {
                hasty("an ADC sample of an operational amplifier shorter than tsamp_int", cx);
            }
            let amplifiers = self.wiring.amplifiers.expect("the chip has them as channels");
            self.voltage(amplifiers[channel - first], cx)
        } else {
            self.voltage(self.net(channel, cx), cx)
        };
        let full = self.full_scale(vcc, cx)?;
        self.isr |= EOSMP;
        Ok(volts.map(|volts| code(volts, full)))
    }

    /// The conversion of `channel`, by the bit `place` of ADC_CHSELR, ends,
    /// with the 12-bit `code` if it is known: load ADC_DR, set the flags, and
    /// go on as the mode says. Whether the next conversion has to be started,
    /// by ADSTART or a hardware trigger.
    fn done(
        &mut self,
        (place, channel): (usize, usize),
        code: Option<u16>,
        cx: &mut BusCx,
    ) -> bool {
        let raw = code.map(|code| code & self.raw_mask());
        if self.isr & EOC == 0 || self.cfgr1 & OVRMOD != 0 {
            self.dr = raw.map(|raw| if self.cfgr1 & ALIGN != 0 { raw << 4 } else { raw });
        }
        if self.isr & EOC != 0 {
            self.isr |= OVR;
        }
        self.isr |= EOC;
        self.converted_at = cx.cycle;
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
        self.next = self.following(Some(place));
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
        let [tim1, second] = self.wiring.triggers;
        let net = if self.cfgr1 & EXTSEL == EXTSEL_TIM1_TRGO { tim1 } else { second };
        Some((net.expect("ADC_CFGR1 takes no other source"), edges))
    }

    /// Refuse the hardware trigger that `value`, an ADC_CFGR1, enables, unless
    /// the chip has it and it is modelled (table 14-2).
    fn trigger_check(&self, value: u32) -> Result<(), PeripheralFault> {
        match value & EXTSEL {
            _ if value & EXTEN == 0 => Ok(()),
            EXTSEL_TIM1_TRGO => Ok(()),
            EXTSEL_TIM1_CC4 => refused("TIM1_CC4 as the hardware trigger of the ADC (EXTSEL)"),
            extsel
                if extsel == self.traits.second_trigger.1 && self.wiring.triggers[1].is_some() =>
            {
                Ok(())
            }
            EXTSEL_EXTI11 if self.traits.sequenced => {
                refused("EXTI's line 11 as the hardware trigger of the ADC (EXTSEL)")
            }
            _ => refused("a reserved hardware trigger of the ADC (EXTSEL)"),
        }
    }

    /// Whether the analog watchdog watches `channel` (table 14-4).
    fn watched(&self, channel: usize) -> bool {
        let all = self.cfgr1 & AWDSGL == 0;
        // PY32F031 Reference Manual V0.6 section 14.11.4.
        let first = u32::from(self.traits.sequenced);
        let single = ((self.cfgr1 & AWDCH) >> 26) + first == channel as u32;
        self.cfgr1 & AWDEN != 0 && (all || single)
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
        self.found = true;
        if self.traits.has_vrefbuf() {
            self.ccsr |= if self.ccsr & CALSEL != 0 { CALSUC | OFFSUC } else { OFFSUC };
        }
        self.ready_at = cx.cycle + self.clock(cx).cycles(AFTER_CALIBRATION);
        self.hold(false, cx);
        self.tell_gate(cx);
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

    /// Drive the DMA request and the watchdog's output, if they changed, and
    /// tell the gate.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        self.tell_gate(cx);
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

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        if let Some(value) = self.sequenced_read(offset) {
            return Ok(value);
        }
        Ok(match offset {
            reg::ISR => self.isr,
            reg::IER => self.ier,
            reg::CR => {
                bit(self.aden, ADEN)
                    | bit(self.adstart, ADSTART)
                    | bit(self.vrefbuf_since.is_some(), VREFBUF_EN)
                    | (self.vrefbuf_sel as u32) << VREFBUF_SEL.trailing_zeros()
                    | bit(self.calibrating.is_some(), ADCAL)
            }
            reg::CFGR1 => self.cfgr1,
            reg::CFGR2 => self.cfgr2,
            reg::SMPR => self.smpr[0],
            reg::TR => self.tr,
            reg::CHSELR => self.chselr,
            reg::DR => {
                // The next conversion may be waiting for this read.
                cx.wake();
                let settled = self.converted_at + self.clock(cx).cycles(2);
                let waits = self.traits.sequenced && self.cfgr1 & WAIT != 0;
                if waits && self.isr & EOC != 0 && cx.cycle < settled {
                    let by = "ADC_DR within a cycle of the ADC's clock of EOC, with WAIT";
                    cx.report(Finding::busy(cx.time(), by));
                }
                self.isr &= !EOC;
                if self.dr.is_none() {
                    let by = "ADC_DR after a conversion of an unknown voltage";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                u32::from(self.dr.unwrap_or(0))
            }
            reg::CCSR => self.ccsr | bit(self.calibrating.is_some(), CALON),
            reg::CCR => self.ccr,
            offset if self.is_factor(&reg::FOUND, offset) => {
                if !self.found || self.calibrating.is_some() {
                    return undefined("reading a calibration factor before a calibration");
                }
                0
            }
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Set ADCAL, ADEN, ADDIS, ADSTP or ADSTART. Writing 0 to them does
    /// nothing. VREFBUF_EN and VREFBUF_SEL are as written.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.vrefbuf_write(value, cx)?;
        if value & ADDIS != 0 {
            if !self.aden {
                return undefined(
                    "ADDIS with ADEN clear, which the hardware clears after a single sequence",
                );
            }
            if self.adstart || value & ADSTART != 0 {
                return undefined("ADDIS with ADSTART set");
            }
            // TODO: measure on hardware how long ADDIS stays set (the model:
            // not at all).
            self.stop(cx);
            return Ok(());
        }
        if value & ADCAL != 0 && self.calibrating.is_none() {
            if self.aden || value & ADEN != 0 {
                return undefined("ADCAL with ADEN set");
            }
            if self.cfgr2 & CKMODE_HSI != 0 {
                return undefined("ADCAL with the ADC on the HSI, not PCLK");
            }
            self.ccsr &= !(self.traits.outcomes() | CALBYP);
            let halves = self.traits.calibration;
            self.calibrating = Some(cx.cycle + self.clock(cx).cycles(halves));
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

    /// Take VREFBUF_EN and VREFBUF_SEL from `value`, an ADC_CR.
    fn vrefbuf_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(vrefbuf) = &self.wiring.vrefbuf else { return Ok(()) };
        let select = ((value & VREFBUF_SEL) >> VREFBUF_SEL.trailing_zeros()) as usize;
        if select >= vrefbuf.volts.len() {
            return refused(
                "a voltage of VREFBUF that the manual reserves (Vrefbuff_sel in ADC_CR)",
            );
        }
        let enabled = value & VREFBUF_EN != 0;
        if enabled != self.vrefbuf_since.is_some() || select != self.vrefbuf_sel {
            self.vrefbuf_since = enabled.then(|| cx.time());
            self.vrefbuf_sel = select;
            cx.drive(vrefbuf.on, drive(enabled));
            for (bit, driver) in vrefbuf.select.into_iter().enumerate() {
                cx.drive(driver, drive(select >> bit & 1 != 0));
            }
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
        if self.channels() == 0 {
            return undefined("ADSTART with no channel in ADC_CHSELR");
        }
        let alone = self.traits.an1065 && self.chselr == 1;
        if alone && mode & (CONT | DISCEN) != 0 && mode & SCANDIR == 0 {
            return undefined(
                "converting ADC channel 0 alone with CONT or DISCEN but without SCANDIR, which \
                 AN1065 says fails",
            );
        }
        if mode & AWDEN != 0 {
            if !self.traits.sequenced && mode & AWDSGL != 0 && mode & AWDCH == 0 {
                return undefined("an ADC watchdog on channel 0 alone, which has no effect");
            }
            let low = u32::from(!self.raw_mask() & 0xFFF);
            // HT's reset value is the top of the range, whatever the
            // resolution.
            if self.tr & low != 0 || (self.tr >> 16 & low != 0 && self.tr >> 16 != 0xFFF) {
                return undefined("thresholds in ADC_TR with bits that the resolution lacks");
            }
        }
        let (hz, vcc) = (self.hz(cx), self.vcc(cx)?);
        let most = self.traits.fastest[usize::from(vcc >= 2.3)];
        let own = self.traits.on_vrefbuf.clone().filter(|_| self.vrefbuf_since.is_some());
        if !own.unwrap_or(self.traits.slowest..=most).contains(&hz) {
            let (kind, time) = (FindingKind::ClockFrequency, cx.time());
            let by = "the ADC, whose clock is outside its range";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        let clocks = &cx.shared::<Shared>().clocks;
        let on_hsi = self.traits.sequenced && self.cfgr2 & CKMODE_HSI != 0;
        if on_hsi && 2 * hz * clocks.apb_divider() > clocks.hclk() {
            let (kind, time) = (FindingKind::ClockFrequency, cx.time());
            let by = "the ADC on the HSI, faster than half of PCLK";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        if cx.cycle < self.ready_at {
            cx.report(Finding::busy(cx.time(), "the ADC, within 8 clock cycles of ADEN"));
        }
        self.ccsr &= !CALBYP;
        self.adstart = true;
        self.starts += 1;
        self.served = false;
        Ok(())
    }

    fn cfgr1_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let changed = self.cfgr1 ^ value;
        if self.adstart && changed & !DMAEN != 0 {
            return undefined("a write to ADC_CFGR1 with ADSTART set");
        }
        if self.aden && changed & RESSEL != 0 {
            return undefined("a change of RESSEL with ADEN set");
        }
        if self.traits.keeps_cont && self.aden && changed & !value & CONT != 0 {
            return undefined("clearing CONT with ADEN set, which Puya's AN1065 or AN1038 forbids");
        }
        if value & (CONT | DISCEN) == CONT | DISCEN {
            return undefined("CONT together with DISCEN in ADC_CFGR1");
        }
        self.trigger_check(value)?;
        let watched = ((value & AWDCH) >> 26) + u32::from(self.traits.sequenced);
        if value & AWDEN != 0 && self.traits.channels() >> watched & 1 == 0 {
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

    fn cfgr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.aden || self.calibrating.is_some() {
            return undefined("a write to ADC_CFGR2 with ADEN or ADCAL set");
        }
        if value >> 28 & 0b111 == 0b111 {
            return refused("a reserved CKMODE in ADC_CFGR2");
        }
        self.cfgr2 = value;
        Ok(())
    }

    fn chselr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.chselr != value {
            if self.aden {
                return undefined("a change of the ADC's channels with ADEN set");
            }
            self.chselr = value;
            self.next = None;
        }
        Ok(())
    }

    /// The register at `offset`, if it is one that the PY32F031 has elsewhere
    /// than the other chips.
    fn sequenced_read(&self, offset: u32) -> Option<u32> {
        if !self.traits.sequenced {
            return None;
        }
        Some(match offset {
            offset if offset == reg::F031_SMPR[0] => self.smpr[0],
            offset if offset == reg::F031_SMPR[1] => self.smpr[1],
            reg::F031_CHSELR => self.chselr,
            offset if offset == reg::F031_SEQR[0] => self.seqr[0],
            offset if offset == reg::F031_SEQR[1] => self.seqr[1],
            _ => return None,
        })
    }

    /// Write one of the registers of [`Regs::sequenced_read`].
    fn sequenced_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let index = |offsets: [u32; 2]| offsets.iter().position(|&other| other == offset);
        let (smpr, seqr) = (index(reg::F031_SMPR), index(reg::F031_SEQR));
        let bits = match (smpr, seqr) {
            (Some(0), _) => 0x3FFF_FFFF,
            (_, Some(0)) => 0xFFFF_FFFF,
            (_, Some(_)) => 0x0FFF_FFFF,
            // ADC_SMPR1 and ADC_CHSELR.
            _ => 0x7FFF,
        };
        if value & !bits != 0 {
            return refused("a reserved bit of an ADC register");
        }
        if self.adstart {
            return undefined("a write to the ADC's settings with ADSTART set");
        }
        if let Some(index) = smpr {
            self.smpr[index] = value;
        } else if let Some(index) = seqr {
            if (0..8).any(|place| value >> (4 * place) & 0xF == 0xF) {
                return refused("the reserved channel 15 in ADC_SEQR0 or ADC_SEQR1");
            }
            if self.aden && self.seqr[index] != value {
                return undefined("a change of the ADC's channels with ADEN set");
            }
            self.seqr[index] = value;
        } else {
            self.chselr_write(value)?;
        }
        Ok(())
    }

    /// Whether `offset` is one of `registers`, which the PY32F002B lacks.
    fn is_factor(&self, registers: &[u32], offset: u32) -> bool {
        !self.traits.has_vrefbuf() && registers.contains(&offset)
    }

    fn factor_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        if value != 0 {
            return refused("a calibration factor other than the one of the last calibration");
        }
        self.factors[usize::from(offset == reg::FACTORS[1])] = true;
        Ok(())
    }

    fn ccsr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.calibrating.is_some() {
            return undefined("a write to ADC_CCSR during a calibration");
        }
        if value & CALSET != 0 && self.factors != [true; 2] {
            return refused("CALSET in ADC_CCSR without calibration factors");
        }
        let outcomes = self.ccsr & self.traits.outcomes() & !value;
        // PY32F002B-C Reference Manual V1.0 section 13.4.10: software sets
        // CALBYP, and only the hardware clears it.
        let bypass = (value | self.ccsr) & CALBYP;
        self.ccsr = value & (CALSET | CALSMP | CALSEL) | outcomes | bypass;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_factor(&reg::FACTORS, offset) {
            return self.factor_write(offset, value);
        }
        if self.traits.sequenced {
            match offset {
                reg::CR if value & MSBSEL != 0 => return refused("MSBSEL in ADC_CR"),
                reg::CCSR if value & CALSET != 0 => {
                    return refused("CALSET in ADC_CCSR, whose data has no register");
                }
                _ => {}
            }
        }
        if self.sequenced_read(offset).is_some() {
            return self.sequenced_write(offset, value);
        }
        let vrefbuf = self.traits.has_vrefbuf();
        let bits = match offset {
            reg::ISR | reg::IER => FLAGS,
            reg::CR if vrefbuf => ADCAL | VREFBUF_SEL | VREFBUF_EN | ADSTP | ADSTART | ADDIS | ADEN,
            reg::CR => ADCAL | ADSTP | ADSTART | ADEN,
            reg::CFGR1 => CFGR1_BITS,
            reg::CFGR2 => CKMODE,
            reg::SMPR => SMP,
            reg::TR => TR_BITS,
            reg::CHSELR => self.traits.channels() | self.traits.idle_channels,
            reg::DR => 0xFFFF,
            reg::CCSR if self.traits.has_calbyp => {
                CALON | self.traits.outcomes() | CALBYP | CALSMP | CALSEL
            }
            reg::CCSR if vrefbuf && value & (CALSET | CALBYP) != 0 => {
                return refused("CALSET and CALBYP in ADC_CCSR");
            }
            reg::CCSR => CALON | self.traits.outcomes() | CALSET | CALSMP | CALSEL,
            reg::CCR if self.traits.sequenced => TSVREFINTEN,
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
            reg::CR => self.cr_write(value, cx)?,
            reg::CFGR1 => self.cfgr1_write(value)?,
            reg::CFGR2 => self.cfgr2_write(value)?,
            reg::SMPR => self.smpr[0] = value,
            reg::TR => self.tr = value,
            reg::CHSELR => self.chselr_write(value)?,
            reg::CCSR => self.ccsr_write(value)?,
            reg::CCR => {
                let since = |bit, was: Option<Time>| {
                    (value & bit != 0).then(|| was.unwrap_or_else(|| cx.time()))
                };
                let vrefen = if self.traits.sequenced { TSVREFINTEN } else { VREFEN };
                self.vrefint_since = since(vrefen, self.vrefint_since);
                self.sensor_since = since(TSEN, self.sensor_since);
                cx.drive(self.wiring.sensor_on, drive(value & TSEN != 0));
                if let Some(vrefbuf) = &self.wiring.vrefbuf {
                    cx.drive(vrefbuf.vrefen, drive(value & vrefen != 0));
                }
                self.ccr = value;
            }
            // ADC_DR is read-only.
            _ => {}
        }
        Ok(())
    }

    /// The offset of the register that an access is to.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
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
        let offset = self.access_check(addr, size, cx)?;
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
        let offset = self.access_check(addr, size, cx)?;
        let result = self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx));
        self.outputs_drive(cx);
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
        if self.aden || self.calibrating.is_some() {
            self.hold(false, cx);
        }
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
