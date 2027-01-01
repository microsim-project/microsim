//! The comparators, COMP1 and COMP2: the PY32F030 Reference Manual V1.6 ("RM")
//! chapter 15.
//!
//! The PY32F030 Datasheet V1.8 ("DS") has their delays, in table 5-26. They
//! are parameters of the chip's description, and so are those of the PY32F003
//! and the PY32F002A, from their own datasheets.
//!
//! An async peripheral for each (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function wakes when the comparison, the
//! settings or the output changes.
//!
//! A comparator is high while the voltage of its positive input is at or above
//! that of its negative input. INPSEL and INMSEL select the inputs (sections
//! 15.4.1 and 15.4.3): pins, whatever the mode of their GPIO, VCC, or a
//! quarter, a half, three quarters or all of VREFINT, the parameter of the
//! chip's description. With WINMODE a comparator takes the other's positive
//! input instead (section 15.3.5). An input whose voltage nobody knows is a
//! finding, and the comparator is low.
//!
//! INMSEL 0101 selects the temperature sensor of the ADC (see [`crate::adc`]),
//! which TSEN in ADC_CCR switches on, and which starts within tSTART(TS), 120
//! µs. It follows the temperature that the test gives, and is a fault without
//! one, outside the -40 °C to 110 °C of the junction, and while it is off.
//!
//! HYST switches the hysteresis of both comparators on, 20 mV: the output rises
//! 10 mV above the negative input, and falls 10 mV below it.
// TODO: measure on hardware: where the 20 mV lie. No document says.
//!
//! The output follows a change of the comparison after the propagation delay,
//! tD: 40 to 70 ns in high speed mode and 0.9 to 2.3 µs in medium speed mode,
//! for a step of 200 mV with an overdrive of 100 mV. A comparison that
//! changes back within it changes nothing. A latch then takes the level at the
//! next edge of the comparator's clock, and the filter, with FLTEN, passes it
//! on once it has held for FLTCNT + 1 periods (figure 15-3). RCC_CCIPR selects
//! the clock: PCLK, or the LSI or the LSE (section 15.3.3).
// TODO: measure on hardware: whether an output without the filter waits for
// the clock. Section 15.3.3 has a latch on it, but the notes of section 8.6.17
// ask for the clock only before FLTEN.
//!
//! POLARITY reverses the output, which goes to COMP_OUT, to the pins as the
//! signal `<name>_OUT`, and to EXTI's line 17 or 18, whose interrupt it is. A
//! comparator that is off is low before POLARITY.
// TODO: measure on hardware: what COMP_OUT reads with the comparator off and
// POLARITY set.
//!
//! A comparator is low until it has started: tSTART after EN, up to 5 µs, or up
//! to 15 µs in medium speed mode, and for a part of VREFINT tSTART_SCALER after
//! SCALER_EN, 100 to 200 µs. A chip starts at its own values of these
//! parameters. Reading COMP_OUT before the longest that DS gives is a finding,
//! as another chip may not have started yet.
//!
//! LOCK makes COMPx_CSR read-only but for PWRMODE, until the chip is reset
//! (section 15.3.4).
//!
//! COMP1_CSR's HYST and SCALER_EN are for both comparators. COMP2 needs
//! SCALER_EN for a part of VREFINT too (Puya's application note AN1065 V1.6
//! section 6).
//!
//! RCC_APBENR2 stops a comparator's PCLK and the clock of its latch and filter
//! (section 15.3.7). One that is on then holds its output, which is a finding,
//! and goes on from the comparison as it is when the clock is back. That is a
//! fault on the LSI or the LSE, and with an APB prescaler above 1, as the model
//! does not know which edge comes first then.
//!
//! No document says what a register does while RCC_APBENR2 has its clock off.
//! Puya's HAL reads COMPx_CSR before it enables the clock, and clears bits in
//! the other comparator's. The model has that work while the registers are 0,
//! as they are from reset: they read as 0, and writing 0 does nothing.
// TODO: measure on hardware: what the registers read with the clock off once
// they are not 0, and whether a write is lost.
//!
//! Not modelled, and a fault:
//!
//! - any other access with the clock off
//! - reserved inputs and bits
//! - a part of VREFINT without SCALER_EN, and WINMODE in both comparators,
//!   which section 15.4.1 rules out
//! - a change of COMPx_FR while the comparator is on (section 15.3.8)
//! - Stop mode with a comparator that is on and has PCLK as its clock (section
//!   15.3.3), or that is in high speed mode with the low-power regulator
//!   (section 15.3.7)
//! - a reset by RCC_APBRSTR2 of a comparator that is locked, of which sections
//!   15.3.3 and 15.3.4 do not say whether it ends the lock
//! - the comparators as ETR, clears or captures of the timers, which
//!   [`crate::syscfg`] and [`crate::timer`] refuse
//!
//! The PY32F002B's comparators ([`f002b_add`]) differ in what follows. By
//! the PY32F002B Reference Manual V1.0 chapter 14 and the PY32F002B Datasheet
//! V1.8 tables 5-25, 5-28 and 5-29:
//!
//! - They have other inputs, one speed, and no hysteresis and no lock. Only
//!   COMP1 has WINMODE.
//! - Their propagation delay, tD, is 200 ns for a rising output and 150 ns for
//!   a falling one, typical, and they start within tSTART, 5 µs.
//! - The positive input of COMP2 can be VREFCMP: 1 to 16 sixteenths, by
//!   COMP1_CSR's COMP_VCDIV, of VREFBUF or, with COMP_VCSEL, of VCC. It takes
//!   tstart_VREFCMP to start after COMP_VCDIV_EN, 10 to 15 µs, and VREFBUF
//!   tstart_VREFBUF after it is on, as long.
//! - VREFBUF is the ADC's (see [`crate::adc`]), at the voltage that ADC_CR's
//!   `Vrefbuff_sel` selects. VREFCMP from it while ADC_CR has it off is a
//!   fault, and so is VREFCMP from VCC while it is on, as "VREFBUF is not
//!   available" then.
//! - They run on in Stop mode on either regulator (section 14.3.5).
//!
//! The PY32F002B-C's comparators ([`f002b_c_add`]) are those but for this, by
//! the PY32F002B-C Reference Manual V1.0 chapter 14:
//!
//! - VREFCMP from VREFBUF needs VREFEN in ADC_CCR too (section 14.3.8), without
//!   which it is a fault.
//! - COMP_OUT is the output before POLARITY (section 14.4.1), which reverses
//!   `<name>_OUT` alone.
//!
//! The PY32F040's ([`f040_add`]) are the PY32F030's but for this, by the
//! PY32F040 Reference Manual V0.2 chapter 16 and the PY32F040 Datasheet V1.1
//! table 5-28:
//!
//! - INPSEL and INNSEL are elsewhere and select more pins. There is no lock,
//!   and HYST is each comparator's own.
//! - The negative input can be a voltage divider's, which COMP_VCDIV_EN
//!   switches on: 1 to 64 parts in 64 of VCC, by COMP_VCDIV. All three are in
//!   COMP1_CSR and for both comparators.
//! - With COMP_VCSEL the divider is on VREFBUF. The negative input can also be
//!   VREFBUF itself, or VREF1P2, which is VREFINT. These are the ADC's (see
//!   [`crate::adc::f040`]): VREFBUF needs VREFBUFFERE in ADC_CR2, and VREFINT
//!   TSVREFE, without which they are a fault. They start with these bits,
//!   within tstart_VREFBUF and tstart_VREFINT. VREFBUF at or above VCC is a
//!   fault too.
//! - It can be the output of an operational amplifier (see [`crate::opa`]),
//!   OPA1 for COMP1 and OPA2 for COMP2.
//! - The temperature sensor needs TSVREFE in ADC_CR2.
//!
//! The PY32F07x's COMP1 and COMP2 are those, and COMP3 ([`comp3_add`]) is but
//! for this, by the PY32F07X Reference Manual V0.2 chapter 18:
//!
//! - INPSEL and INNSEL select five pins each, and the latter OPA3.
//! - It has no window mode, and no divider for its negative input.
//! - Its clock is COMP3SEL's in RCC_CCIPR.
//!
//! The outputs of the DAC (see [`crate::dac`]) are inputs of the three: the
//! first of COMP1, the second of COMP2 and either of COMP3.
//!
//! The PY32F040-E's ([`f040_e_add`]) are the PY32F040's but for this, by the
//! PY32F040-E Reference Manual V0.2 chapter 17:
//!
//! - COMP_VCSEL has two bits, which switch the divider off or put it on VCC, on
//!   VREFBUF or on VREF1P2. There is no COMP_VCDIV_EN.
//! - INPSEL 0000 of COMP1 and 1001 of COMP2 are the output of the operational
//!   amplifier, and INNSEL 1111 is the pin that this was.
//!
//! The PY32F071-E's and PY32F072-E's COMP1 and COMP2 are the PY32F040-E's, with
//! the DAC as the PY32F07x's have it, and COMP3 ([`comp3_f07x_e_add`]) is the
//! PY32F07x's but for this, by the PY32F07X-E Reference Manual V0.2 section
//! 18.4.5:
//!
//! - INPSEL 0100 is the output of OPA3, and PC7 is a negative input alone.
//! - INNSEL 1010 is the divider of COMP1_CSR.
//!
//! The PY32F031's ([`f031_add`]) are the PY32F030's but for this, by the
//! PY32F031 Reference Manual V0.6 chapter 15 and the PY32F031 Datasheet V1.1
//! table 5-30:
//!
//! - INPSEL and INMSEL select other pins, and the outputs of the operational
//!   amplifiers.
//! - A pin has to be in analog mode, with its bit in PA_ANA2EN to PF_ANA2EN of
//!   SYSCFG, without which it is a fault (section 15.3.2).
//! - The negative input can be VREFCMP, the divider of the PY32F040, which
//!   COMP_VCSEL has on VCC, and without it on VREFBUF. No document says how
//!   long it or VREFBUF takes to start, and the model has both start at once.
//! - PWRMODE 10 and 11 are high speed mode too. Stop mode on the low-power
//!   regulator needs VREFCMP on VCC (section 15.3.7).
//! - COMP_OUT is the output before POLARITY (section 15.4.1).
//! - HYST is each comparator's own, and is a fault, as no document gives the
//!   voltage of the hysteresis.
//!
//! The PY32F032's ([`f032_add`]) are the PY32F031's but for this, by the
//! PY32F032 Reference Manual (Chinese) V0.3 chapter 15 and the PY32F032
//! Datasheet V0.11 table 5-30:
//!
//! - INPSEL and INMSEL are elsewhere, and both amplifiers are inputs of either
//!   comparator on either side. VREFINT needs VREFINT_EN in ADC_CCR and
//!   VREFBUF, on its own or in the divider, VREFBUF_EN in VREFBUF_CR.
//! - The divider is that of COMP_CCSR, a register of COMP1 for both.
//! - The inputs have to be in analog mode. SYSCFG has no bits for them.
//! - PWRMODE has one bit. HYST is 20 mV, each comparator's own.
//! - COMP_OUT is the output after POLARITY, and LOCK leaves nothing writable.
//! - EXTI and the timers have an output of their own, the signals
//!   [`interrupt_of`] and [`timer_input_of`]. With INT_OUT_SEL it is that of
//!   the pin. Without it, it skips the latch and the filter, and follows the
//!   comparison after tD alone. POLARITY reverses both.
//! - The output of the timer that BLANKSEL selects holds the timers' one low
//!   while it is high.
//!
//! The PY32L090's ([`l090_add`]) are the PY32F032's but for this, by the
//! PY32L090 Reference Manual (Chinese) V0.2 chapter 14 and the PY32L090
//! Datasheet V1.4 table 5-41:
//!
//! - INPSEL and INMSEL select other pins, each of which needs its bit in
//!   PA_ANA2EN to PD_ANA2EN of SYSCFG, the DAC and the one amplifier.
//! - BLANKSEL selects one of five timers' outputs.
//! - LOCK leaves PWRMODE of COMP2 writable (section 14.5.4).
//! - VREFBUF has 0.6 V and 2.5 V too.
// The PY32T090 Reference Manual V0.3 section 15.5 has COMP_OUT before POLARITY,
// and no note that LOCK leaves PWRMODE. Its figure 15-5 has the hysteresis
// below the negative input alone. The model takes the PY32L090's own manual,
// which does not say where the hysteresis is.
// TODO: check the three on hardware.
// Section 15.3.2 asks for the bits of the inputs in SYSCFG's P*_ANA2EN, but
// section 10.1.8 has them for PA9 and PA10 alone.
// Section 15.5.1 has INT_OUT_SEL for the output inside the chip alone, and so
// does Puya's HAL. Figure 15-1 has it before the pin and COMP_OUT too. By the
// same figure the blanking is on the way to the timers alone, where the text
// has both choices of INT_OUT_SEL "can be blanked".
// TODO: check both on hardware.
// TODO: measure on hardware: the hysteresis of the PY32F031, and how long its
// VREFCMP and VREFBUF take to start.
// Section 16.4.1 does not say that VREF1P2 needs TSVREFE. HAL_COMP_Init of
// Puya's HAL sets it for that input. It does so for VREFBUF too, which works
// without it in Puya's example ADC_Vrefbuf.
// TODO: check on hardware: whether COMP_VCDIV_EN switches VREFBUF on by itself.
// Section 14.4.1 of the manual says so of VREFINT alone. And what else
// COMP_VCSEL makes unavailable: the same section has VREFINT there too, which
// the ADC's model does not know of.
// TODO: check on hardware whether COMP1_CSR takes writes with COMP2's clock on
// alone, which are a fault until then. HAL_COMP_Init of Puya's HAL writes it so
// for COMP2.
// The PY32F040-E's manual asks for TSVREFE for VREF1P2 as INNSEL 1101 alone.
// Its COMP_VCSEL has no such note, and HAL_COMP_Init of Puya's HAL does not set
// TSVREFE for the divider on VREF1P2, so the model does not ask for it there.
// Its field COMP_VCDIV is 100000 after reset by the table of section 17.4.1,
// and 0 by the reset value of the register, which the model takes.
// TODO: check both on hardware.
// TODO: an input above VCC - 1.5 V, the end of the PY32F002B's range in table
// 5-25, as a finding.

use std::iter;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId, Rails};
use microsim_core::sim::{Measured, Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::{self, Gate, Hold};
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::adc::{JUNCTION, Sensor};
use crate::kernel::Kernel;
use crate::limits::{START_UP_UNKNOWN, StartUp, Started};
use crate::opa::output_of;
use crate::rcc::COMPSEL;
use crate::syscfg::f040::analog2_of;
use crate::vrefbuf;

pub mod reg {
    pub const CSR: u32 = 0x00;
    pub const FR: u32 = 0x04;
    /// COMP_CCSR of the PY32F032, in COMP1.
    pub const CCSR: u32 = 0x08;
}

// COMPx_CSR, sections 15.4.1 and 15.4.3.
pub const EN: u32 = 1 << 0;
/// In COMP1_CSR only.
pub const SCALER_EN: u32 = 1 << 1;
pub const INMSEL: u32 = 0xF << 4;
pub const INPSEL: u32 = 0b11 << 8;
pub const WINMODE: u32 = 1 << 11;
pub const POLARITY: u32 = 1 << 15;
/// In COMP1_CSR only.
pub const HYST: u32 = 1 << 16;
pub const PWRMODE: u32 = 0b11 << 18;
const MEDIUM_SPEED: u32 = 0b01 << 18;
pub const COMP_OUT: u32 = 1 << 30;
pub const LOCK: u32 = 1 << 31;
const BOTH_HAVE: u32 = EN | INMSEL | INPSEL | WINMODE | POLARITY | PWRMODE | COMP_OUT | LOCK;

// The PY32F002B's: PY32F002B Reference Manual V1.0 sections 14.4.1 and 14.4.3.
/// INNSEL of COMP1 and INMSEL of COMP2.
pub const F002B_INMSEL: u32 = 1 << 5;
/// In COMP2_CSR only: VREFCMP, not PA3.
pub const F002B_INPSEL: u32 = 1 << 9;
/// In COMP1_CSR only, as the next two and WINMODE are.
pub const VCDIV: u32 = 0xF << 22;
pub const VCDIV_EN: u32 = 1 << 26;
pub const VCSEL: u32 = 1 << 27;
const F002B_BOTH_HAVE: u32 = EN | F002B_INMSEL | POLARITY | COMP_OUT;

// The PY32F040's: PY32F040 Reference Manual V0.2 sections 16.4.1 and 16.4.3. It
// has VCDIV_EN and VCSEL where the PY32F002B does.
/// In COMP2_CSR only, where COMP1_CSR has [`HYST`].
pub const F040_COMP2_HYST: u32 = 1 << 1;
pub const F040_INNSEL: u32 = 0xF << 2;
pub const F040_INPSEL: u32 = 0xF << 6;
/// In COMP1_CSR only.
pub const F040_VCDIV: u32 = 0x3F << 20;
/// `COMP_VCSEL` of the PY32F040-E, in COMP1_CSR only: PY32F040-E Reference
/// Manual V0.2 section 17.4.1.
pub const F040_E_VCSEL: u32 = 0b11 << 26;
pub const F040_E_VCSEL_VCC: u32 = 0b01 << 26;
pub const F040_E_VCSEL_VREFBUF: u32 = 0b10 << 26;
pub const F040_E_VCSEL_VREF1P2: u32 = 0b11 << 26;
const F040_BOTH_HAVE: u32 =
    EN | F040_INNSEL | F040_INPSEL | WINMODE | POLARITY | PWRMODE | COMP_OUT;

// The PY32F031's: PY32F031 Reference Manual V0.6 sections 15.4.1 and 15.4.3.
// The other bits are where another chip has them.
pub const F031_INMSEL: u32 = 0b111 << 5;
/// COMP1_CSR lacks the upper bit.
pub const F031_INPSEL: u32 = 0b111 << 8;
const F031_BOTH_HAVE: u32 =
    EN | F031_INMSEL | INPSEL | WINMODE | POLARITY | HYST | PWRMODE | COMP_OUT | LOCK;

// The PY32F032's: PY32F032 Reference Manual V0.3 sections 15.5.1, 15.5.3 and
// 15.5.4. The other bits are where the PY32F030 has them.
/// Those of COMP1_CSR and COMP2_CSR.
pub const F032_INMSEL: [u32; 2] = [0b111 << 2, 0xF << 1];
pub const F032_INPSEL: u32 = 0b111 << 5;
pub const BLANKSEL: u32 = 0b111 << 12;
pub const INT_OUT_SEL: u32 = 1 << 29;
const F032_BOTH_HAVE: u32 = EN
    | F032_INPSEL
    | WINMODE
    | BLANKSEL
    | POLARITY
    | HYST
    | MEDIUM_SPEED
    | INT_OUT_SEL
    | COMP_OUT
    | LOCK;
pub const VREFCMP_EN: u32 = 1 << 0;
pub const SSEL: u32 = 1 << 7;
const CCSR_BITS: u32 = 0xFF;
/// Where [`Regs::settings`] has COMP_CCSR, whose COMP_VCDIV is then
/// [`F040_VCDIV`]. COMP1_CSR has nothing there.
const CCSR_SHIFT: u32 = 19;

/// The outputs that BLANKSEL selects, from 001 on: TIM1_OC4, TIM1_OC5 and
/// TIM3_OC3.
const BLANKS: &[&str] = &["TIM1_CH4", "TIM1_OC5", "TIM3_CH3"];
/// Those of the PY32L090, whose manual has them in section 14.5.1.
const L090_BLANKS: &[&str] = &["TIM1_CH4", "TIM2_CH3", "TIM3_CH3", "TIM15_CH2", "PWM_CH3"];

// COMPx_FR, sections 15.4.2 and 15.4.4.
pub const FLTEN: u32 = 1 << 0;
const FLTCNT: u32 = 0xFFFF << 16;

/// The registers of a comparator, with the reset values of section 15.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CSR", offset: reg::CSR, reset: Some(0) },
    ModelledRegister { name: "FR", offset: reg::FR, reset: Some(0) },
];

/// Those of the PY32F032's COMP1.
pub const F032_COMP1_REGISTERS: &[ModelledRegister] = &[
    REGISTERS[0],
    REGISTERS[1],
    ModelledRegister { name: "CCSR", offset: reg::CCSR, reset: Some(0) },
];

/// The signals of a comparator on the pins.
pub const SIGNALS: &[(&str, Direction)] = &[("OUT", Direction::Out)];

/// The pins of the positive inputs, by INPSEL. The fourth of COMP1 is reserved.
const PLUS: [&[(char, usize)]; 2] =
    [&[('B', 8), ('B', 2), ('A', 1)], &[('B', 4), ('B', 6), ('A', 3), ('F', 3)]];

/// The pins of the PY32F040's positive inputs, by INPSEL.
const F040_PLUS: [[(char, usize); 15]; 2] = [
    [
        ('C', 0),
        ('C', 1),
        ('C', 2),
        ('C', 3),
        ('A', 0),
        ('A', 1),
        ('A', 2),
        ('A', 3),
        ('A', 4),
        ('A', 5),
        ('A', 6),
        ('A', 7),
        ('B', 4),
        ('B', 5),
        ('B', 6),
    ],
    [
        ('A', 0),
        ('A', 1),
        ('A', 2),
        ('A', 3),
        ('A', 4),
        ('A', 5),
        ('B', 1),
        ('B', 2),
        ('B', 10),
        ('B', 12),
        ('B', 13),
        ('B', 14),
        ('B', 4),
        ('B', 6),
        ('B', 7),
    ],
];

/// The INPSEL with the output of the operational amplifier on the PY32F040-E,
/// whose other inputs are the PY32F040's. INNSEL 1111 is the pin that the
/// PY32F040 has here, PC0 and PB12: PY32F040-E Reference Manual V0.2 sections
/// 17.4.1 and 17.4.3.
const F040_E_AMPLIFIED: [usize; 2] = [0, 9];

/// Those of its negative inputs, by INNSEL.
const F040_MINUS: [[(char, usize); 10]; 2] = [
    [
        ('A', 0),
        ('A', 1),
        ('A', 2),
        ('A', 3),
        ('A', 4),
        ('A', 5),
        ('A', 6),
        ('A', 7),
        ('C', 4),
        ('C', 5),
    ],
    [
        ('C', 0),
        ('C', 1),
        ('C', 2),
        ('C', 3),
        ('A', 0),
        ('A', 1),
        ('B', 0),
        ('B', 1),
        ('B', 2),
        ('B', 3),
    ],
];

/// The pins of COMP3 of the PY32F07x, by its INPSEL and its INNSEL: PY32F07X
/// Reference Manual V0.2 section 18.4.5. The last is no input of INPSEL on the
/// PY32F071-E and the PY32F072-E.
const COMP3_PINS: [(char, usize); 5] = [('A', 5), ('B', 1), ('B', 11), ('B', 14), ('C', 7)];

/// The pins of the PY32F031's positive inputs, by INPSEL. The next is the
/// output of the operational amplifier.
const F031_PLUS: [&[(char, usize)]; 2] = [
    &[('B', 8), ('B', 2), ('A', 1)],
    &[('B', 6), ('B', 4), ('A', 5), ('A', 4), ('A', 3), ('F', 3)],
];

/// Its negative inputs, by INMSEL.
const F031_MINUS: [[Option<Input>; 8]; 2] = [
    [
        Some(Input::Pin(('B', 1))),
        None,
        Some(Input::Pin(('A', 0))),
        None,
        Some(Input::Sensor),
        None,
        Some(Input::Divider),
        None,
    ],
    [
        Some(Input::Pin(('B', 7))),
        Some(Input::Pin(('B', 3))),
        Some(Input::Pin(('A', 2))),
        Some(Input::Sensor),
        Some(Input::Divider),
        None,
        None,
        None,
    ],
];

/// The PY32F032's positive inputs, by INPSEL.
const F032_PLUS: [&[Input]; 2] = [
    &[
        Input::Pin(('B', 8)),
        Input::Pin(('B', 2)),
        Input::Pin(('A', 1)),
        Input::AmplifierOf(0),
        Input::AmplifierOf(1),
    ],
    &[
        Input::Pin(('B', 4)),
        Input::Pin(('B', 6)),
        Input::Pin(('A', 3)),
        Input::Pin(('F', 3)),
        Input::AmplifierOf(0),
        Input::AmplifierOf(1),
    ],
];

/// Its negative inputs, by INMSEL.
const F032_MINUS: [&[Input]; 2] = [
    &[
        Input::Pin(('B', 1)),
        Input::Pin(('A', 0)),
        Input::AmplifierOf(0),
        Input::Divider,
        Input::Sensor,
        Input::Vrefint,
        Input::Vrefbuf,
        Input::AmplifierOf(1),
    ],
    &[
        Input::Pin(('A', 2)),
        Input::Pin(('B', 7)),
        Input::Pin(('B', 3)),
        Input::Divider,
        Input::Sensor,
        Input::Vrefint,
        Input::Vrefbuf,
        Input::AmplifierOf(0),
        Input::AmplifierOf(1),
    ],
];

/// The PY32L090's positive inputs, by INPSEL: PY32L090 Reference Manual V0.2
/// sections 14.5.1 and 14.5.4, as the next.
const L090_PLUS: [&[Input]; 2] = [
    &[
        Input::AmplifierOf(0),
        Input::Dac,
        Input::Pin(('C', 15)),
        Input::Pin(('D', 0)),
        Input::Pin(('D', 1)),
    ],
    &[
        Input::Dac,
        Input::AmplifierOf(0),
        Input::Pin(('B', 14)),
        Input::Pin(('C', 3)),
        Input::Pin(('C', 4)),
    ],
];

/// Its negative inputs, by INMSEL.
const L090_MINUS: [&[Input]; 2] = [
    &[
        Input::Pin(('C', 5)),
        Input::Pin(('A', 1)),
        Input::Dac,
        Input::Divider,
        Input::Sensor,
        Input::Vrefint,
        Input::Vrefbuf,
        Input::Pin(('A', 13)),
    ],
    &[
        Input::Pin(('A', 13)),
        Input::Pin(('B', 15)),
        Input::Dac,
        Input::Divider,
        Input::Sensor,
        Input::Vrefint,
        Input::Vrefbuf,
        Input::Pin(('C', 0)),
    ],
];

/// The pins among them, which SYSCFG connects.
const L090_PINS: [&[(char, usize)]; 2] = [
    &[('C', 15), ('D', 0), ('D', 1), ('C', 5), ('A', 1)],
    &[('B', 14), ('C', 3), ('C', 4), ('A', 13), ('B', 15), ('C', 0)],
];

/// Half of Vhys of DS table 5-26, in volts.
const HALF_HYSTERESIS: f64 = 0.010;

/// What the comparators of the chips differ in.
struct Traits {
    /// The bits of COMP1_CSR to COMP3_CSR.
    bits: [u32; 3],
    /// The bits that the other comparator looks at: what selects the positive
    /// input, for the window mode, and for COMP2 and COMP3, what only COMP1
    /// has.
    wired: &'static [u32],
    /// Those of these that switch a reference on, or select it.
    reference: u32,
    /// The inputs that the registers select.
    inputs: fn(&Regs, &BusCx) -> Result<Inputs, PeripheralFault>,
    /// The inputs by INPSEL and by INMSEL of COMP1 and of COMP2, and the bits
    /// of the latter, for [`Regs::f032_inputs`].
    plus: [&'static [Input]; 2],
    minus: [&'static [Input]; 2],
    inmsel: [u32; 2],
    /// What the divider of [`Input::Divider`] is on.
    divided: fn(&Regs, &BusCx) -> Result<Divided, PeripheralFault>,
    /// The parameters with the propagation delay of a rising and of a falling
    /// comparison, in high speed and in medium speed mode.
    delay: [[&'static str; 2]; 2],
    /// The parameters with the start-up time in high speed and in medium speed
    /// mode.
    start: [&'static str; 2],
    /// The parameter with the start-up time of the reference, the scaler or
    /// VREFCMP, that COMP1_CSR's bit [`Traits::reference`] switches on, and of
    /// VREFBUF, if a document gives them.
    reference_start: Option<&'static str>,
    vrefbuf_start: Option<&'static str>,
    /// High speed mode does not work on the low-power regulator.
    needs_main_regulator: bool,
    /// Nor does the divider on VREFBUF.
    vrefbuf_needs_main_regulator: bool,
    /// The inputs that need a bit in PA_ANA2EN to PF_ANA2EN of SYSCFG.
    analog2: &'static [&'static [(char, usize)]],
    /// The parameters with the voltages of VREFBUF, each after its
    /// `Vrefbuff_sel`.
    vrefbuf: &'static [(usize, &'static str)],
    /// The ADC's VREFINT and an operational amplifier are inputs.
    takes_internal: bool,
    /// The bit of the ADC that switches the temperature sensor on, as its model
    /// names the signal, if the sensor is an input.
    sensor: Option<&'static str>,
    /// VREFBUF needs VREFEN in ADC_CCR.
    needs_vrefen: bool,
    /// COMP_OUT is the output before POLARITY, not after it.
    reads_before_polarity: bool,
    /// The bit of each comparator that switches its hysteresis on, unless
    /// COMP1_CSR's HYST does for both.
    own_hysteresis: Option<[u32; 3]>,
    /// What LOCK leaves writable in each register.
    unlocked: [u32; 3],
    /// EXTI and the timers have outputs of their own, and COMP1 has COMP_CCSR.
    has_internal_output: bool,
    /// The outputs that BLANKSEL selects, from 001 on.
    blanks: &'static [&'static str],
}

const F030: Traits = Traits {
    bits: [BOTH_HAVE | HYST | SCALER_EN, BOTH_HAVE, 0],
    wired: &[1 << 8, 1 << 9, WINMODE, HYST, SCALER_EN],
    reference: SCALER_EN,
    inputs: Regs::inputs,
    plus: [&[]; 2],
    minus: [&[]; 2],
    inmsel: [0; 2],
    divided: Regs::f040_divided,
    delay: [["tD(HS)"; 2], ["tD(MS)"; 2]],
    start: ["tSTART(HS)", "tSTART(MS)"],
    reference_start: Some("tSTART_SCALER"),
    vrefbuf_start: Some("tstart_VREFBUF"),
    needs_main_regulator: true,
    vrefbuf_needs_main_regulator: false,
    analog2: &[],
    vrefbuf: &[],
    takes_internal: false,
    sensor: Some("ADC_TSEN"),
    needs_vrefen: false,
    reads_before_polarity: false,
    own_hysteresis: None,
    unlocked: [PWRMODE; 3],
    has_internal_output: false,
    blanks: &[],
};

/// The PY32F002B has no medium speed mode.
const F002B: Traits = Traits {
    bits: [F002B_BOTH_HAVE | WINMODE | VCDIV | VCDIV_EN | VCSEL, F002B_BOTH_HAVE | F002B_INPSEL, 0],
    wired: &[F002B_INPSEL, 1 << 22, 1 << 23, 1 << 24, 1 << 25, VCDIV_EN, VCSEL],
    reference: VCDIV_EN,
    inputs: Regs::f002b_inputs,
    plus: [&[]; 2],
    minus: [&[]; 2],
    inmsel: [0; 2],
    divided: Regs::f040_divided,
    delay: [["tD(rise)", "tD(fall)"]; 2],
    start: ["tSTART(COMP)"; 2],
    reference_start: Some("tstart_VREFCMP"),
    vrefbuf_start: Some("tstart_VREFBUF"),
    needs_main_regulator: false,
    vrefbuf_needs_main_regulator: false,
    analog2: &[],
    takes_internal: false,
    sensor: None,
    vrefbuf: &[(0, "VREF15"), (1, "VREF20"), (2, "VREF25")],
    needs_vrefen: false,
    reads_before_polarity: false,
    own_hysteresis: None,
    unlocked: [0; 3],
    has_internal_output: false,
    blanks: &[],
};

const F002B_C: Traits = Traits { needs_vrefen: true, reads_before_polarity: true, ..F002B };

const F040: Traits = Traits {
    bits: [
        F040_BOTH_HAVE | HYST | F040_VCDIV | VCDIV_EN | VCSEL,
        F040_BOTH_HAVE | F040_COMP2_HYST,
        0,
    ],
    wired: &[
        1 << 6,
        1 << 7,
        1 << 8,
        1 << 9,
        WINMODE,
        1 << 20,
        1 << 21,
        1 << 22,
        1 << 23,
        1 << 24,
        1 << 25,
        VCDIV_EN,
        VCSEL,
    ],
    reference: VCDIV_EN,
    inputs: Regs::f040_inputs,
    vrefbuf: &[(1, "VREFBUF21"), (2, "VREFBUF26")],
    takes_internal: true,
    // TSVREFE, which switches VREFINT on too.
    sensor: Some("ADC_VREFEN"),
    own_hysteresis: Some([HYST, F040_COMP2_HYST, F040_COMP2_HYST]),
    ..F030
};

/// Its two bits of COMP_VCSEL are where the PY32F040 has VCDIV_EN and VCSEL.
const F040_E: Traits = Traits {
    reference: F040_E_VCSEL,
    inputs: Regs::f040_e_inputs,
    divided: Regs::f040_e_divided,
    vrefbuf: &[(0, "VREFBUF15"), (1, "VREFBUF20"), (2, "VREFBUF25")],
    ..F040
};

/// COMP3 looks at no other comparator here, and none looks at it.
const COMP3: Traits = Traits {
    bits: [0, 0, F040_BOTH_HAVE & !WINMODE | F040_COMP2_HYST],
    wired: &[],
    inputs: Regs::comp3_inputs,
    ..F040
};

/// That of the PY32F071-E and the PY32F072-E looks at the divider of COMP1_CSR.
const COMP3_E: Traits = Traits {
    bits: COMP3.bits,
    wired: &[1 << 20, 1 << 21, 1 << 22, 1 << 23, 1 << 24, 1 << 25, 1 << 26, 1 << 27],
    inputs: Regs::comp3_e_inputs,
    ..F040_E
};

const F031: Traits = Traits {
    bits: [F031_BOTH_HAVE | F040_VCDIV | VCDIV_EN | VCSEL, F031_BOTH_HAVE | F031_INPSEL, 0],
    wired: &[
        1 << 8,
        1 << 9,
        1 << 10,
        WINMODE,
        1 << 20,
        1 << 21,
        1 << 22,
        1 << 23,
        1 << 24,
        1 << 25,
        VCDIV_EN,
        VCSEL,
    ],
    reference: VCDIV_EN,
    inputs: Regs::f031_inputs,
    divided: Regs::f031_divided,
    reference_start: None,
    vrefbuf_start: None,
    vrefbuf_needs_main_regulator: true,
    analog2: &[F031_PLUS[0], F031_PLUS[1], &[('B', 1), ('A', 0)], &[('B', 7), ('B', 3), ('A', 2)]],
    vrefbuf: &[(0, "VREF10"), (1, "VREF15"), (2, "VREF20"), (3, "VREF25")],
    takes_internal: true,
    sensor: Some("ADC_TSEN"),
    reads_before_polarity: true,
    ..F030
};

const F032: Traits = Traits {
    bits: [F032_BOTH_HAVE | F032_INMSEL[0], F032_BOTH_HAVE | F032_INMSEL[1], 0],
    wired: &[
        1 << 5,
        1 << 6,
        1 << 7,
        WINMODE,
        VREFCMP_EN << CCSR_SHIFT,
        1 << 20,
        1 << 21,
        1 << 22,
        1 << 23,
        1 << 24,
        1 << 25,
        SSEL << CCSR_SHIFT,
    ],
    reference: VREFCMP_EN << CCSR_SHIFT,
    inputs: Regs::f032_inputs,
    plus: F032_PLUS,
    minus: F032_MINUS,
    inmsel: F032_INMSEL,
    divided: Regs::f032_divided,
    vrefbuf_start: Some("tstart_VREFBUF"),
    needs_main_regulator: false,
    vrefbuf_needs_main_regulator: false,
    analog2: &[],
    vrefbuf: &[(0, "VREF1024"), (1, "VREF15"), (2, "VREF20")],
    reads_before_polarity: false,
    own_hysteresis: Some([HYST; 3]),
    unlocked: [0; 3],
    has_internal_output: true,
    blanks: BLANKS,
    ..F031
};

const L090: Traits = Traits {
    bits: [F032_BOTH_HAVE | F032_INMSEL[0]; 3],
    plus: L090_PLUS,
    minus: L090_MINUS,
    inmsel: [F032_INMSEL[0]; 2],
    analog2: &L090_PINS,
    vrefbuf: &[(0, "VREF1024"), (1, "VREF15"), (2, "VREF20"), (3, "VREF25"), (4, "VREF06")],
    unlocked: [0, MEDIUM_SPEED, 0],
    blanks: L090_BLANKS,
    ..F032
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip, which nothing outside it loads.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// What reads of the inputs are reported as.
const BY: &str = "a comparator's input";

/// Add a comparator, with its output `<name>_OUT`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F030, description, chip, cx);
}

/// Add a comparator of the PY32F002B, with its output `<name>_OUT`. The signal
/// `ADC_VREFBUF` says that VREFBUF is on.
pub fn f002b_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F002B, description, chip, cx);
}

/// Add a comparator of the PY32F002B-C, with its output `<name>_OUT`. The
/// signals of [`crate::adc`] say how VREFBUF is.
pub fn f002b_c_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F002B_C, description, chip, cx);
}

/// Add a comparator of the PY32F040, with its output `<name>_OUT`.
pub fn f040_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F040, description, chip, cx);
}

/// Add a comparator of the PY32F040-E, with its output `<name>_OUT`.
pub fn f040_e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F040_E, description, chip, cx);
}

/// Add a comparator of the PY32F031, with its output `<name>_OUT`.
pub fn f031_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F031, description, chip, cx);
}

/// Add a comparator of the PY32F032, with its outputs `<name>_OUT`,
/// [`interrupt_of`] and [`timer_input_of`].
pub fn f032_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F032, description, chip, cx);
}

/// Add a comparator of the PY32L090, with the same outputs.
pub fn l090_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&L090, description, chip, cx);
}

/// The signal of the output that EXTI has of the PY32F032's COMP1, 0, or COMP2.
pub const fn interrupt_of(which: usize) -> &'static str {
    ["COMP1_INT", "COMP2_INT"][which]
}

/// The signal of the output that the timers have of it.
pub const fn timer_input_of(which: usize) -> &'static str {
    ["COMP1_TIM", "COMP2_TIM"][which]
}

/// Add COMP3 of the PY32F07x, with its output `<name>_OUT`.
pub fn comp3_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&COMP3, description, chip, cx);
}

/// Add COMP3 of the PY32F071-E or the PY32F072-E, with its output `<name>_OUT`.
pub fn comp3_f07x_e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&COMP3_E, description, chip, cx);
}

fn add_with(
    traits: &'static Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let which = match description.name.as_str() {
        "COMP1" => 0,
        "COMP2" => 1,
        "COMP3" => 2,
        name => panic!("{name} is not COMP1, COMP2 or COMP3"),
    };
    let wiring = Wiring::new(traits, which, chip, cx);
    let regs = Regs {
        traits,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        which,
        wiring: Arc::new(wiring),
        csr: 0,
        fr: 0,
        ccsr: 0,
        reference_since: Time::ZERO,
        enabled: None,
        above: false,
        clear: true,
        latching: None,
        latched: false,
        filtering: None,
        out: false,
        unlatched: false,
        unlatched_at: None,
        driven: None,
        driven_inside: [None; 2],
        aimed: None,
        aimed_at: Time::ZERO,
        supply: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// The start-up time of the parameter `symbol`.
fn start_of(symbol: Option<&str>, chip: &Description, cx: &Context) -> StartUp {
    symbol.map_or(START_UP_UNKNOWN, |symbol| StartUp::of(chip, symbol, cx))
}

/// The ADC's reference VREFBUF, as a comparator sees it.
struct Vrefbuf {
    /// The signals that are high while it is on, the bits of `Vrefbuff_sel`,
    /// and VREFEN, if VREFBUF needs that.
    on: NetId,
    select: [NetId; 3],
    vrefen: Option<NetId>,
    /// Its voltages, in volts, each after its `Vrefbuff_sel`.
    volts: Vec<(usize, f64)>,
    /// tstart_VREFBUF.
    start: StartUp,
}

impl Vrefbuf {
    /// VREFBUF of a chip that has it.
    fn new(traits: &Traits, chip: &Description, cx: &mut Context) -> Option<Self> {
        if traits.vrefbuf.is_empty() {
            return None;
        }
        let start = start_of(traits.vrefbuf_start, chip, cx);
        let [on, select @ ..] = vrefbuf::SIGNALS;
        let volts = |&(select, symbol): &(usize, &str)| {
            (select, cx.voltages.get(symbol).expect("the chip has it").as_volts())
        };
        Some(Vrefbuf {
            volts: traits.vrefbuf.iter().map(volts).collect(),
            on: cx.signal(on),
            select: select.map(|signal| cx.signal(signal)),
            vrefen: traits.needs_vrefen.then(|| cx.signal("ADC_VREFEN")),
            start,
        })
    }

    /// The signals whose changes matter.
    fn nets(&self) -> impl Iterator<Item = NetId> {
        [self.on].into_iter().chain(self.select).chain(self.vrefen)
    }

    /// Whether it is on.
    fn is_on(&self, cx: &BusCx) -> bool {
        cx.nets.level(self.on) == Level::High
    }

    /// Its voltage, and since when it is on with that.
    fn get(&self, cx: &BusCx) -> Result<(f64, Time), PeripheralFault> {
        if !self.is_on(cx) {
            return undefined("a comparator on VREFBUF or a part of it, which the ADC has off");
        }
        if self.vrefen.is_some_and(|net| cx.nets.level(net) != Level::High) {
            return undefined("a comparator on a part of VREFBUF with ADC_CCR's VREFEN clear");
        }
        let [first, second, third] = self.select;
        let selected = vrefbuf::select_of([self.on, first, second, third], cx).expect("it is on");
        let since = self.nets().map(|net| cx.nets.stretch_at(net, cx.time()).0).max();
        let volts = self.volts.iter().find(|&&(select, _)| select == selected);
        let &(_, volts) = volts.expect("the ADC refuses other voltages");
        Ok((volts, since.unwrap_or_default()))
    }
}

/// What a comparator is connected to.
struct Wiring {
    out: DriverId,
    inside: Option<Inside>,
    /// This comparator's bits [`Traits::wired`]. COMP3 has none.
    own: Vec<DriverId>,
    /// The other's, which for COMP3 is COMP1.
    others: Vec<NetId>,
    /// The comparator proper, which registers aim at its inputs.
    crossing: InputId,
    /// Two that see VCC rise and fall, while a part of it is compared.
    supply: [InputId; 2],
    rails: Rails,
    /// This chip's internal reference, in volts.
    vrefint: f64,
    /// VREFBUF, on a chip with it.
    vrefbuf: Option<Vrefbuf>,
    /// The signal that is high while the ADC's VREFINT is on, and
    /// tstart_VREFINT, if that is an input.
    vrefint_on: Option<(NetId, StartUp)>,
    sensor: Option<SensorInput>,
    /// The outputs of the operational amplifiers with the numbers of COMP1, of
    /// COMP2 and of this comparator, if they are.
    amplifiers: Option<[NetId; 3]>,
    /// The outputs of the DAC inside the chip, if it has one.
    dac: Option<[NetId; 2]>,
    /// The signals of the bits that connect the inputs in [`Traits::analog2`].
    analog2: Vec<((char, usize), NetId)>,
    /// This chip's propagation delays, by [`Traits::delay`].
    delay: [[Time; 2]; 2],
    /// The start-up times, by [`Traits::start`].
    start: [StartUp; 2],
    /// That of the reference, [`Traits::reference_start`].
    reference_start: StartUp,
}

/// The outputs of the PY32F032's comparators inside the chip.
struct Inside {
    /// [`interrupt_of`] and [`timer_input_of`].
    outputs: [DriverId; 2],
    /// [`Traits::blanks`].
    blanks: Vec<NetId>,
}

impl Wiring {
    fn new(traits: &Traits, which: usize, chip: &Description, cx: &mut Context) -> Self {
        let mut wires = |which: usize| -> Vec<NetId> {
            let name = |bit: &u32| format!("COMP{}_CSR{}", which + 1, bit.trailing_zeros());
            traits.wired.iter().map(|bit| cx.signal(&name(bit))).collect()
        };
        let own = if which < 2 { wires(which) } else { Vec::new() };
        let others = wires(usize::from(which == 0));
        let out = cx.signal(&format!("COMP{}_OUT", which + 1));
        let inside = traits.has_internal_output.then(|| {
            let outputs = [interrupt_of(which), timer_input_of(which)].map(|name| cx.signal(name));
            Inside {
                outputs: outputs.map(|net| cx.sim.driver_add(net, INTERNAL)),
                blanks: traits.blanks.iter().map(|name| cx.signal(name)).collect(),
            }
        });
        let rails = cx.sim.rails(cx.sim.component()).expect("the chip has rails");
        let vrefbuf = Vrefbuf::new(traits, chip, cx);
        let amplifiers = traits
            .takes_internal
            .then(|| [0, 1, which].map(|which| cx.signal(&output_of("OPA", which))));
        let dac = chip.peripheral("DAC").is_some();
        let dac = dac.then(|| [0, 1].map(|channel| cx.signal(&output_of("DAC", channel))));
        let vrefint_on = traits
            .takes_internal
            .then(|| (cx.signal("ADC_VREFEN"), StartUp::of(chip, "tstart_VREFINT", cx)));
        let sensor = traits.sensor.map(|on| SensorInput::new(on, which, chip, cx));
        let delay = traits.delay.map(|delays| delays.map(|symbol| cx.time(symbol)));
        let start = traits.start.map(|symbol| StartUp::of(chip, symbol, cx));
        let reference_start = start_of(traits.reference_start, chip, cx);
        let analog2 = traits.analog2.iter().copied().flatten();
        let analog2 =
            analog2.map(|&(port, pin)| ((port, pin), cx.signal(&analog2_of(port, pin)))).collect();
        let mut crossing = || {
            let (net, against, volts) = resting(rails);
            cx.sim.nets_mut().crossing_add_movable(net, against, volts, Time::ZERO)
        };
        Wiring {
            crossing: crossing(),
            supply: [crossing(), crossing()],
            out: cx.sim.driver_add(out, INTERNAL),
            inside,
            own: own.into_iter().map(|net| cx.sim.driver_add(net, INTERNAL)).collect(),
            others,
            vrefbuf,
            vrefint_on,
            sensor,
            amplifiers,
            dac,
            analog2,
            delay,
            start,
            reference_start,
            rails,
            vrefint: cx.voltages.get("VREFINT").expect("the chip has a VREFINT").as_volts(),
        }
    }
}

/// The temperature sensor as an input.
struct SensorInput {
    /// The net with its voltage.
    output: NetId,
    /// The signal that is high while it is on.
    on: NetId,
    start: StartUp,
    temperature: Option<Measured<f64>>,
}

impl SensorInput {
    /// The comparators share a net, which the first has a task drive as the
    /// temperature changes.
    fn new(on: &str, which: usize, chip: &Description, cx: &mut Context) -> SensorInput {
        let output = cx.signal("ADC_TS_VIN");
        let temperature = cx.temperature.clone();
        if let Some(temperature) = temperature.clone().filter(|_| which == 0) {
            let (driver, sensor) = (cx.sim.driver_add(output, INTERNAL), Sensor::new(&cx.voltages));
            cx.sim.powered_spawn(move |cx| {
                let temperature = temperature.clone();
                async move {
                    loop {
                        let celsius = temperature.now(&cx).filter(|now| JUNCTION.contains(now));
                        let volts = celsius.map(|celsius| Voltage::from(sensor.volts(celsius)));
                        cx.drive(driver, volts.map_or(Drive::Unknown, Drive::Voltage));
                        temperature.changed(&cx).await;
                    }
                }
            });
        }
        let start = StartUp::of(chip, "tSTART(TS)", cx);
        SensorInput { output, on: cx.signal(on), start, temperature }
    }

    /// Its net, and when it has started.
    fn get(&self, cx: &BusCx) -> Result<(NetId, Started), PeripheralFault> {
        let (since, level) = cx.nets.stretch_at(self.on, cx.time());
        if level != Level::High {
            return undefined("a comparator on the temperature sensor, which the ADC has off");
        }
        let temperature = self.temperature.as_ref();
        let Some(celsius) = temperature.and_then(|given| cx.measure(given, cx.time())) else {
            return refused(
                "a comparator on the temperature sensor without a temperature for it to measure \
                 (Config::temperature, or the Die of a part built by name)",
            );
        };
        if !JUNCTION.contains(&celsius) {
            return undefined("the temperature sensor outside -40 to 110 degrees C");
        }
        Ok((self.output, Started::after(since, self.start)))
    }
}

/// What a comparator compares: a net against a voltage above another.
type Aim = (NetId, NetId, Voltage);

/// Where a comparator that is off is aimed: at what never changes.
fn resting(rails: Rails) -> Aim {
    (rails.gnd, rails.gnd, Voltage::from_volts(1))
}

/// Catch up, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    let (others, buffer, vcc, blanks): (_, Vec<_>, _, Vec<_>) = cx.regs(|regs| {
        let wiring = &regs.wiring;
        let buffer = wiring.vrefbuf.iter().flat_map(Vrefbuf::nets);
        let sensor = wiring.sensor.iter().flat_map(|sensor| [sensor.on, sensor.output]);
        let analog2 = wiring.analog2.iter().map(|&(_, net)| net);
        let vrefint = wiring.vrefint_on.map(|(net, _)| net);
        let buffer = buffer.chain(vrefint).chain(sensor).chain(analog2).collect();
        let blanks =
            wiring.inside.iter().flat_map(|inside| inside.blanks.iter().copied()).collect();
        (wiring.others.clone(), buffer, wiring.rails.vcc, blanks)
    });
    loop {
        let wake = cx.access(|regs, bus| {
            let wake = regs.catch_up(bus);
            regs.drive_out(bus);
            wake.unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let input = cx.regs(|regs| regs.enabled.and(regs.aimed)).map(|(net, ..)| net);
        // The timers blank a comparator that is off too.
        let blanks = blanks.iter().map(|&net| cx.changed(net));
        if let Some(input) = input {
            let vcc = cx.regs(|regs| regs.supply).map(|_| vcc);
            let nets =
                others.iter().copied().chain([input]).chain(buffer.iter().copied()).chain(vcc);
            let nets = nets.map(|net| cx.changed(net));
            let cycles = wake.map(|cycle| cx.until(cycle));
            let others = blanks.chain(cycles).chain(nets);
            first([cx.written(), cx.clock_changed()].into_iter().chain(others)).await;
        } else {
            first([cx.written()].into_iter().chain(blanks)).await;
        }
    }
}

/// A comparator that is on.
#[derive(Clone, Copy)]
struct Enabled {
    kernel: Kernel,
    since: Time,
}

/// An input of a comparator.
#[derive(Clone, Copy)]
enum Input {
    Pin((char, usize)),
    /// Another net.
    Net(NetId),
    /// The DAC's only output.
    Dac,
    /// A part of VCC or VREFBUF.
    Divider,
    /// The temperature sensor.
    Sensor,
    /// VREF1P2.
    Vrefint,
    Vrefbuf,
    /// The operational amplifier with the comparator's number.
    Amplifier,
    /// OPA1, 0, or OPA2, 1.
    AmplifierOf(usize),
}

/// What the divider of the PY32F040 is on: its voltage, when it has started, if
/// it is a reference that has to, and VCC, if it depends on that.
type Divided = (f64, Option<Started>, Option<f64>);

/// The inputs that the registers select.
struct Inputs {
    plus: NetId,
    /// The negative input is a voltage above a net.
    against: NetId,
    volts: f64,
    /// When the reference that is one of them has started.
    started: Option<Started>,
    /// VCC, if the reference depends on it.
    vcc: Option<Voltage>,
}

/// The registers, and the comparator behind them.
#[derive(Clone)]
pub struct Regs {
    traits: &'static Traits,
    base: u32,
    names: Names,
    gate: Gate,
    /// 0 for COMP1, 1 for COMP2 and 2 for COMP3.
    which: usize,
    wiring: Arc<Wiring>,
    /// COMPx_CSR, but for COMP_OUT.
    csr: u32,
    fr: u32,
    /// COMP_CCSR of the PY32F032's COMP1.
    ccsr: u32,
    /// When [`Traits::reference`] was last set.
    reference_since: Time,
    enabled: Option<Enabled>,
    /// The comparison.
    above: bool,
    /// The voltages of the inputs were known when last looked at.
    clear: bool,
    /// The comparison differs from the latch, which takes it at this edge of
    /// the clock.
    latching: Option<u64>,
    latched: bool,
    /// The latch differs from the output, which takes it at this edge.
    filtering: Option<u64>,
    /// The output, before POLARITY.
    out: bool,
    /// The output without the latch and the filter, before POLARITY, and the
    /// cycle at which it takes the comparison, if that differs.
    unlatched: bool,
    unlatched_at: Option<u64>,
    /// What the output's net was last driven to.
    driven: Option<bool>,
    /// The same of those in [`Inside::outputs`].
    driven_inside: [Option<bool>; 2],
    /// What the crossing compares, and since when.
    aimed: Option<Aim>,
    aimed_at: Time,
    /// The VCC that [`Wiring::supply`] watches.
    supply: Option<Voltage>,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn drive(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

impl Regs {
    /// 0 in high speed mode, and 1 in medium speed mode.
    fn speed(&self) -> usize {
        usize::from(self.csr & PWRMODE == MEDIUM_SPEED)
    }

    /// The other comparator's bits [`Traits::wired`], as a register has them.
    fn others(&self, cx: &BusCx) -> u32 {
        iter::zip(self.traits.wired, &self.wiring.others)
            .map(|(&bit, &net)| (bit, net))
            .filter(|&(_, net)| cx.nets.level(net) == Level::High)
            .fold(0, |bits, (bit, _)| bits | bit)
    }

    /// COMPx_CSR, with COMP_CCSR in bits that it lacks.
    fn settings(&self) -> u32 {
        self.csr | self.ccsr << CCSR_SHIFT
    }

    /// The bits of COMP1_CSR that are for both comparators.
    fn common(&self, cx: &BusCx) -> u32 {
        if self.which == 0 { self.settings() } else { self.others(cx) }
    }

    /// When the bits of COMP1_CSR that switch a reference on last changed.
    fn reference_since(&self, cx: &BusCx) -> Time {
        if self.which == 0 {
            return self.reference_since;
        }
        iter::zip(self.traits.wired, &self.wiring.others)
            .filter(|&(bit, _)| bit & self.traits.reference != 0)
            .map(|(_, &net)| cx.nets.stretch_at(net, cx.time()).0)
            .max()
            .expect("the comparator needs the bits")
    }

    /// The PY32F002B's inputs: PY32F002B Reference Manual V1.0 sections 14.4.1
    /// and 14.4.3.
    fn f002b_inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        let pads = |(port, pin): (char, usize)| cx.shared::<Shared>().inputs[&port].pads[pin].net;
        let own = self.csr;
        let minus = match (self.which, own & F002B_INMSEL != 0) {
            (0, false) => ('B', 0),
            (0, true) => ('B', 1),
            (_, false) => ('A', 4),
            (_, true) => ('A', 3),
        };
        let against = pads(minus);
        let window = self.which == 0 && own & WINMODE != 0;
        let select = if window { self.others(cx) } else { own };
        if select & F002B_INPSEL != 0 {
            // Against the pin, a voltage above ground is as ground against that
            // much below the pin.
            let (volts, started, vcc) = self.vrefcmp(cx)?;
            let plus = self.wiring.rails.gnd;
            return Ok(Inputs { plus, against, volts: -volts, started: Some(started), vcc });
        }
        let plus = if self.which == 0 && !window { ('B', 1) } else { ('A', 3) };
        Ok(Inputs { plus: pads(plus), against, volts: 0.0, started: None, vcc: None })
    }

    /// VREFCMP, in volts, when it has started, and VCC if it is a part of that.
    fn vrefcmp(&self, cx: &BusCx) -> Result<(f64, Started, Option<Voltage>), PeripheralFault> {
        let csr = self.common(cx);
        if csr & VCDIV_EN == 0 {
            return undefined("a comparator on VREFCMP without COMP1_CSR's COMP_VCDIV_EN");
        }
        let part = f64::from(((csr & VCDIV) >> 22) + 1) / 16.0;
        let started = Started::after(self.reference_since(cx), self.wiring.reference_start);
        let vrefbuf = self.wiring.vrefbuf.as_ref().expect("the chip has a VREFBUF");
        match (csr & VCSEL != 0, vrefbuf.is_on(cx)) {
            (false, _) => {
                let (volts, since) = vrefbuf.get(cx)?;
                Ok((volts * part, started.max(Started::after(since, vrefbuf.start)), None))
            }
            (true, true) => undefined("a comparator on a part of VCC with VREFBUF on"),
            (true, false) => {
                let vcc = self.vcc(cx)?;
                Ok((vcc * part, started, Some(Voltage::from(vcc))))
            }
        }
    }

    /// VCC, in volts.
    fn vcc(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let Rails { vcc, gnd } = self.wiring.rails;
        let Some(vcc) = cx.nets.voltage(vcc, gnd) else {
            return refused("a comparator with no voltage known for VCC");
        };
        Ok(vcc)
    }

    /// Whose INPSEL selects the positive input, and the register with it.
    fn window(&self, cx: &BusCx) -> Result<(usize, u32), PeripheralFault> {
        let (own, others) = (self.csr, self.others(cx));
        match (own & WINMODE != 0, others & WINMODE != 0) {
            (true, true) => undefined("WINMODE set in both comparators"),
            (true, false) => Ok((1 - self.which, others)),
            _ => Ok((self.which, own)),
        }
    }

    /// The PY32F040's inputs: PY32F040 Reference Manual V0.2 sections 16.4.1
    /// and 16.4.3. For COMP2's WINMODE the latter has "COMP2_INP signal of
    /// COMP2", which would do nothing. Figure 16-1 has COMP1's there.
    fn f040_inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        if self.csr & PWRMODE > MEDIUM_SPEED {
            return refused("a reserved value of COMPx_CSR's PWRMODE");
        }
        let (which, select) = self.window(cx)?;
        let pads = |(port, pin): (char, usize)| cx.shared::<Shared>().inputs[&port].pads[pin].net;
        // The DAC's channel with the comparator's number.
        let dac = |which: usize| self.wiring.dac.map(|outputs| outputs[which]);
        let plus = match F040_PLUS[which].get(((select & F040_INPSEL) >> 6) as usize) {
            Some(&plus) => pads(plus),
            None => match dac(which) {
                Some(output) => output,
                None => return refused("the reserved input 1111 of COMPx_CSR's INPSEL"),
            },
        };
        let innsel = (self.csr & F040_INNSEL) >> 2;
        let minus = match F040_MINUS[self.which].get(innsel as usize) {
            Some(&pad) => Input::Pin(pad),
            None => match innsel {
                0b1010 => match dac(self.which) {
                    Some(output) => Input::Net(output),
                    None => return refused("the reserved input 1010 of COMPx_CSR's INNSEL"),
                },
                0b1011 => Input::Divider,
                0b1100 => Input::Sensor,
                0b1101 => Input::Vrefint,
                0b1110 => Input::Vrefbuf,
                _ => Input::Amplifier,
            },
        };
        self.against(plus, minus, cx)
    }

    /// The PY32F040-E's inputs: PY32F040-E Reference Manual V0.2 sections
    /// 17.4.1 and 17.4.3. Those of the PY32F071-E and PY32F072-E have the DAC
    /// too: PY32F07X-E Reference Manual V0.2 sections 18.4.1 and 18.4.3.
    fn f040_e_inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        if self.csr & PWRMODE > MEDIUM_SPEED {
            return refused("a reserved value of COMPx_CSR's PWRMODE");
        }
        let (which, select) = self.window(cx)?;
        let pads = |(port, pin): (char, usize)| cx.shared::<Shared>().inputs[&port].pads[pin].net;
        // The DAC's channel with the comparator's number.
        let dac = |which: usize| self.wiring.dac.map(|outputs| outputs[which]);
        let plus = match ((select & F040_INPSEL) >> 6) as usize {
            inpsel if inpsel == F040_E_AMPLIFIED[which] => {
                self.wiring.amplifiers.expect("the chip has them as inputs")[which]
            }
            inpsel => match (F040_PLUS[which].get(inpsel), dac(which)) {
                (Some(&pad), _) => pads(pad),
                (None, Some(output)) => output,
                (None, None) => {
                    return refused("the reserved input 1111 of COMPx_CSR's INPSEL");
                }
            },
        };
        let innsel = (self.csr & F040_INNSEL) >> 2;
        let minus = match F040_MINUS[self.which].get(innsel as usize) {
            Some(&pad) => Input::Pin(pad),
            None => match innsel {
                0b1010 => match dac(self.which) {
                    Some(output) => Input::Net(output),
                    None => return refused("the reserved input 1010 of COMPx_CSR's INNSEL"),
                },
                0b1011 => Input::Divider,
                0b1100 => Input::Sensor,
                0b1101 => Input::Vrefint,
                0b1110 => Input::Vrefbuf,
                _ => Input::Pin(F040_PLUS[self.which][F040_E_AMPLIFIED[self.which]]),
            },
        };
        self.against(plus, minus, cx)
    }

    /// The PY32F031's inputs: PY32F031 Reference Manual V0.6 sections 15.4.1
    /// and 15.4.3.
    fn f031_inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        if self.csr & HYST != 0 {
            return refused("COMPx_CSR's HYST, whose voltage no document gives");
        }
        let (which, select) = self.window(cx)?;
        let pins = F031_PLUS[which];
        let plus = match ((select & F031_INPSEL) >> 8) as usize {
            inpsel if inpsel < pins.len() => self.analog2_pad(pins[inpsel], cx)?,
            inpsel if inpsel == pins.len() => {
                self.wiring.amplifiers.expect("the chip has them as inputs")[which]
            }
            _ => return refused("the reserved input 111 of COMP2's INPSEL"),
        };
        match self.f031_minus() {
            None => refused("a reserved input of COMPx_CSR's INMSEL"),
            Some(Input::Pin(pad)) => self.against(plus, Input::Net(self.analog2_pad(pad, cx)?), cx),
            Some(minus) => self.against(plus, minus, cx),
        }
    }

    fn f031_minus(&self) -> Option<Input> {
        F031_MINUS[self.which][((self.csr & F031_INMSEL) >> 5) as usize]
    }

    /// The PY32F032's inputs: PY32F032 Reference Manual V0.3 sections 15.5.1
    /// and 15.5.4. The PY32L090's: PY32L090 Reference Manual V0.2 sections
    /// 14.5.1 and 14.5.4.
    fn f032_inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        let (which, select) = self.window(cx)?;
        let inpsel = ((select & F032_INPSEL) >> 5) as usize;
        let Some(&plus) = self.traits.plus[which].get(inpsel) else {
            return refused("a reserved input of COMPx_CSR's INPSEL");
        };
        let plus = match plus {
            Input::Pin(pad) => self.analog2_pad(pad, cx)?,
            input => self.against(self.wiring.rails.gnd, input, cx)?.against,
        };
        let field = self.traits.inmsel[self.which];
        let inmsel = (self.csr & field) >> field.trailing_zeros();
        let Some(&minus) = self.traits.minus[self.which].get(inmsel as usize) else {
            return refused("a reserved input of COMPx_CSR's INMSEL");
        };
        match minus {
            Input::Pin(pad) => self.against(plus, Input::Net(self.analog2_pad(pad, cx)?), cx),
            Input::Vrefint
                if self
                    .wiring
                    .vrefint_on
                    .is_some_and(|(on, _)| cx.nets.level(on) != Level::High) =>
            {
                undefined("a comparator on VREFINT with VREFINT_EN in ADC_CCR clear")
            }
            Input::Vrefbuf => {
                self.f032_vrefbuf_check(cx)?;
                self.against(plus, minus, cx)
            }
            _ => self.against(plus, minus, cx),
        }
    }

    /// What the PY32F032's divider is on: section 15.5.3 of the same.
    fn f032_divided(&self, cx: &BusCx) -> Result<Divided, PeripheralFault> {
        let ccsr = self.common(cx) >> CCSR_SHIFT;
        if ccsr & VREFCMP_EN == 0 {
            return undefined("a comparator on VREFCMP without COMP_CCSR's VREFCMP_EN");
        }
        if ccsr & SSEL != 0 {
            return self.divided_vcc(cx);
        }
        self.f032_vrefbuf_check(cx)?;
        self.divided_vrefbuf(cx)
    }

    fn f032_vrefbuf_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if !self.wiring.vrefbuf.as_ref().is_some_and(|vrefbuf| vrefbuf.is_on(cx)) {
            return undefined(
                "a comparator on VREFBUF or a part of it with VREFBUF_EN in VREFBUF_CR clear",
            );
        }
        Ok(())
    }

    /// The net of a pad that SYSCFG has to connect, if it has a bit for it:
    /// PY32F031 Reference Manual V0.6 section 15.3.2 and PY32F032 Reference
    /// Manual V0.3 section 15.3.2.
    fn analog2_pad(&self, pad: (char, usize), cx: &BusCx) -> Result<NetId, PeripheralFault> {
        let mut pads = self.wiring.analog2.iter();
        let bit = pads.find(|&&(other, _)| other == pad);
        if bit.is_some_and(|&(_, connected)| cx.nets.level(connected) != Level::High) {
            return undefined("a comparator on a pin whose bit in SYSCFG's Px_ANA2EN is clear");
        }
        let port = &cx.shared::<Shared>().inputs[&pad.0];
        if port.analog >> pad.1 & 1 == 0 {
            return undefined("a comparator on a pin that is not in analog mode");
        }
        Ok(port.pads[pad.1].net)
    }

    /// The inputs of the PY32F07x's COMP3: PY32F07X Reference Manual V0.2
    /// section 18.4.5.
    fn comp3_inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        let pin = cx.shared::<Shared>().inputs[&'C'].pads[7].net;
        self.comp3_inputs_with(pin, Input::Amplifier, cx)
    }

    /// Those of the PY32F071-E's and PY32F072-E's: PY32F07X-E Reference Manual
    /// V0.2 section 18.4.5.
    fn comp3_e_inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        let amplifiers = self.wiring.amplifiers.expect("the chip has them as inputs");
        self.comp3_inputs_with(amplifiers[2], Input::Divider, cx)
    }

    /// Those with `fourth` as INPSEL 0100 and `last` as INNSEL 1010.
    fn comp3_inputs_with(
        &self,
        fourth: NetId,
        last: Input,
        cx: &BusCx,
    ) -> Result<Inputs, PeripheralFault> {
        if self.csr & PWRMODE > MEDIUM_SPEED {
            return refused("a reserved value of COMPx_CSR's PWRMODE");
        }
        let pads = |(port, pin): (char, usize)| cx.shared::<Shared>().inputs[&port].pads[pin].net;
        let dac = |select: u32| self.wiring.dac.expect("the chip has a DAC")[select as usize - 5];
        let plus = match (self.csr & F040_INPSEL) >> 6 {
            pin @ 0..4 => pads(COMP3_PINS[pin as usize]),
            4 => fourth,
            output @ 5..7 => dac(output),
            _ => return refused("a reserved input of COMP3_CSR's INPSEL"),
        };
        let minus = match (self.csr & F040_INNSEL) >> 2 {
            pin @ 0..5 => Input::Pin(COMP3_PINS[pin as usize]),
            output @ 5..7 => Input::Net(dac(output)),
            7 => Input::Sensor,
            8 => Input::Vrefint,
            9 => Input::Vrefbuf,
            10 => last,
            _ => return refused("a reserved input of COMP3_CSR's INNSEL"),
        };
        self.against(plus, minus, cx)
    }

    /// The inputs with `plus` as the positive one and `minus` as the negative.
    fn against(&self, plus: NetId, minus: Input, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        let against_volts = |volts, started, vcc: Option<f64>| Inputs {
            plus,
            against: self.wiring.rails.gnd,
            volts,
            started: Some(started),
            vcc: vcc.map(Voltage::from),
        };
        let net = |against| Inputs { plus, against, volts: 0.0, started: None, vcc: None };
        match minus {
            Input::Pin((port, pin)) => Ok(net(cx.shared::<Shared>().inputs[&port].pads[pin].net)),
            Input::Net(output) => Ok(net(output)),
            Input::Dac => Ok(net(self.wiring.dac.expect("the chip has a DAC")[0])),
            Input::Divider => {
                let (volts, reference, vcc) = (self.traits.divided)(self, cx)?;
                let part = f64::from(((self.common(cx) & F040_VCDIV) >> 20) + 1) / 64.0;
                let started = Started::after(self.reference_since(cx), self.wiring.reference_start);
                let started = reference.map_or(started, |reference| started.max(reference));
                Ok(against_volts(volts * part, started, vcc))
            }
            Input::Sensor => {
                let (output, started) = self.sensor().get(cx)?;
                Ok(Inputs { started: Some(started), ..net(output) })
            }
            Input::Vrefint => {
                let (net, start) = self.wiring.vrefint_on.expect("the chip has it as an input");
                if cx.nets.level(net) != Level::High {
                    return undefined("a comparator on VREF1P2 with TSVREFE in ADC_CR2 clear");
                }
                let started = Started::after(cx.nets.stretch_at(net, cx.time()).0, start);
                Ok(against_volts(self.wiring.vrefint, started, None))
            }
            Input::Vrefbuf => {
                let (volts, started, vcc) = self.f040_vrefbuf(cx)?;
                Ok(against_volts(volts, started, Some(vcc)))
            }
            Input::Amplifier => {
                let amplifiers = self.wiring.amplifiers.expect("the chip has them as inputs");
                Ok(net(amplifiers[2]))
            }
            Input::AmplifierOf(which) => {
                let amplifiers = self.wiring.amplifiers.expect("the chip has them as inputs");
                Ok(net(amplifiers[which]))
            }
        }
    }

    /// What the PY32F040's divider is on.
    fn f040_divided(&self, cx: &BusCx) -> Result<Divided, PeripheralFault> {
        let csr = self.common(cx);
        if csr & VCDIV_EN == 0 {
            return undefined("a comparator on the divider without COMP1_CSR's COMP_VCDIV_EN");
        }
        if csr & VCSEL != 0 { self.divided_vrefbuf(cx) } else { self.divided_vcc(cx) }
    }

    /// What the PY32F040-E's divider is on.
    fn f040_e_divided(&self, cx: &BusCx) -> Result<Divided, PeripheralFault> {
        match self.common(cx) & F040_E_VCSEL {
            F040_E_VCSEL_VCC => self.divided_vcc(cx),
            F040_E_VCSEL_VREFBUF => self.divided_vrefbuf(cx),
            F040_E_VCSEL_VREF1P2 => Ok((self.wiring.vrefint, None, None)),
            _ => undefined("a comparator on the divider with COMP1_CSR's COMP_VCSEL at 00"),
        }
    }

    /// What the PY32F031's divider is on: PY32F031 Reference Manual V0.6
    /// section 15.4.1.
    fn f031_divided(&self, cx: &BusCx) -> Result<Divided, PeripheralFault> {
        match self.common(cx) & (VCDIV_EN | VCSEL) {
            VCDIV_EN => self.divided_vrefbuf(cx),
            bits if bits & VCDIV_EN != 0 => self.divided_vcc(cx),
            _ => undefined("a comparator on VREFCMP without COMP1_CSR's VCDIV_EN"),
        }
    }

    fn divided_vcc(&self, cx: &BusCx) -> Result<Divided, PeripheralFault> {
        let vcc = self.vcc(cx)?;
        Ok((vcc, None, Some(vcc)))
    }

    fn divided_vrefbuf(&self, cx: &BusCx) -> Result<Divided, PeripheralFault> {
        let (volts, started, vcc) = self.f040_vrefbuf(cx)?;
        Ok((volts, Some(started), Some(vcc)))
    }

    /// The PY32F040's VREFBUF, in volts, when it has started, and VCC, which
    /// has to be above it.
    fn f040_vrefbuf(&self, cx: &BusCx) -> Result<(f64, Started, f64), PeripheralFault> {
        let vrefbuf = self.wiring.vrefbuf.as_ref().expect("the chip has a VREFBUF");
        let (volts, since) = vrefbuf.get(cx)?;
        let vcc = self.vcc(cx)?;
        if volts >= vcc {
            return undefined("a comparator on VREFBUF with VCC no higher than it");
        }
        Ok((volts, Started::after(since, vrefbuf.start), vcc))
    }

    fn sensor(&self) -> &SensorInput {
        self.wiring.sensor.as_ref().expect("the chip has it as an input")
    }

    fn inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        let (which, select) = self.window(cx)?;
        let pads = |(port, pin): (char, usize)| cx.shared::<Shared>().inputs[&port].pads[pin].net;
        let Some(&plus) = PLUS[which].get(((select & INPSEL) >> 8) as usize) else {
            return refused("the reserved input 11 of COMP1's INPSEL");
        };
        let (against, volts, started) = self.minus(pads, cx)?;
        Ok(Inputs { plus: pads(plus), against, volts, started, vcc: None })
    }

    /// The negative input: a voltage above a net, and when the scaler has
    /// started, if it is a part of VREFINT.
    // TODO: measure on hardware: which of COMP2's INMSEL 0001 and 0010 is half
    // of VREFINT. The table of section 15.4.3 has it as 0010, where that of
    // COMP1 and Puya's HAL, for both comparators, have 0001.
    fn minus(
        &self,
        pads: impl Fn((char, usize)) -> NetId,
        cx: &BusCx,
    ) -> Result<(NetId, f64, Option<Started>), PeripheralFault> {
        let rails = self.wiring.rails;
        let pin = |pad| Ok((pads(pad), 0.0, None));
        let quarters = match ((self.csr & INMSEL) >> 4, self.which) {
            (4, _) => return Ok((rails.vcc, 0.0, None)),
            (5, _) => {
                let (output, started) = self.sensor().get(cx)?;
                return Ok((output, 0.0, Some(started)));
            }
            (6, 0) => return pin(('B', 1)),
            (6, _) => return pin(('B', 3)),
            (7, 0) => return refused("the reserved input 0111 of COMP1's INMSEL"),
            (7, _) => return pin(('B', 7)),
            (8, 0) => return pin(('A', 0)),
            (8, _) => return pin(('A', 2)),
            (1, _) => 2.0,
            (2, _) => 3.0,
            (3, _) => 4.0,
            // "Others: 1/4 VREFINT".
            _ => 1.0,
        };
        if self.common(cx) & SCALER_EN == 0 {
            return undefined("a comparator on a part of VREFINT without COMP1_CSR's SCALER_EN");
        }
        let started = Started::after(self.reference_since(cx), self.wiring.reference_start);
        Ok((rails.gnd, self.wiring.vrefint * quarters / 4.0, Some(started)))
    }

    /// When the comparator has started, and the reference that is its input.
    fn ready(&self, enabled: Enabled, reference: Option<Started>) -> Started {
        let ready = Started::after(enabled.since, self.wiring.start[self.speed()]);
        reference.map_or(ready, |started| ready.max(started))
    }

    /// What the crossing compares, by the comparison so far.
    fn aim_at(&self, inputs: &Inputs, cx: &BusCx) -> Aim {
        let on = match self.traits.own_hysteresis {
            Some(bits) => self.csr & bits[self.which],
            None => self.common(cx) & HYST,
        };
        let hysteresis = match (on != 0, self.above) {
            (false, _) => 0.0,
            (true, false) => HALF_HYSTERESIS,
            (true, true) => -HALF_HYSTERESIS,
        };
        let microvolts = ((inputs.volts + hysteresis) * 1e6).round() as i64;
        (inputs.plus, inputs.against, Voltage::from_uv(microvolts))
    }

    /// Have the crossing compare `aim`, so that it wakes the function.
    fn aim(&mut self, aim: Aim, cx: &mut BusCx) {
        if self.aimed != Some(aim) {
            (self.aimed, self.aimed_at) = (Some(aim), cx.time());
            let (net, against, volts) = aim;
            cx.crossing_aim(self.wiring.crossing, net, against, volts);
        }
    }

    /// Have two crossings watch VCC, if the input is a part of it, so that a
    /// change of it wakes the function.
    fn supply_watch(&mut self, vcc: Option<Voltage>, cx: &mut BusCx) {
        if self.supply == vcc {
            return;
        }
        self.supply = vcc;
        let rails = self.wiring.rails;
        for (crossing, aside) in iter::zip(self.wiring.supply, [-10, 10]) {
            let near = |vcc: Voltage| (rails.vcc, rails.gnd, Voltage::from_uv(vcc.as_uv() + aside));
            let (net, against, volts) = vcc.map_or(resting(rails), near);
            cx.crossing_aim(crossing, net, against, volts);
        }
    }

    /// Whether the comparator is high now, by the voltages of its inputs. One
    /// that nobody knows is a finding.
    fn compare(&mut self, inputs: &Inputs, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let (net, against, volts) = self.aim_at(inputs, cx);
        let level = cx.nets.crossing(net, against, volts);
        let was_clear =
            std::mem::replace(&mut self.clear, matches!(level, Level::High | Level::Low));
        if self.clear || !was_clear {
            return Ok(level == Level::High);
        }
        let gnd = self.wiring.rails.gnd;
        let unknown = [net, against].into_iter().find(|&net| cx.nets.voltage(net, gnd).is_none());
        match unknown {
            Some(net) if net != self.wiring.rails.vcc => cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            }),
            _ => return refused("a comparator with no voltage known for VCC"),
        }
        Ok(false)
    }

    /// Bring the output up to the cycle being processed. The next cycle at
    /// which something changes by itself.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(enabled) = self.enabled else {
            self.aim(resting(self.wiring.rails), cx);
            self.supply_watch(None, cx);
            return Ok(None);
        };
        let kernel = enabled.kernel;
        self.pass_on(kernel, cx);
        self.unlatched_pass(cx);
        let inputs = (self.traits.inputs)(self, cx)?;
        self.supply_watch(inputs.vcc, cx);
        let (now, ready) = (cx.time(), self.ready(enabled, inputs.started).chip);
        let above = now >= ready && self.compare(&inputs, cx)?;
        if above != self.above {
            self.above = above;
            // The crossing knows when, between two cycles.
            let crossed = cx.nets.reading_stretch_at(self.wiring.crossing, cx.time()).0;
            let since = crossed.max(self.aimed_at).max(ready).min(now);
            let at = since + self.wiring.delay[self.speed()][usize::from(!above)];
            self.latching = match self.latching {
                Some(_) => None,
                None => Some(kernel.at_or_after(at, cx)),
            };
            self.unlatched_at = match self.unlatched_at {
                Some(_) => None,
                None => Some(cx.clock.edge_at_or_after(at)),
            };
            self.pass_on(kernel, cx);
            self.unlatched_pass(cx);
        }
        self.aim(self.aim_at(&inputs, cx), cx);
        let starts = (now < ready).then(|| cx.clock.edge_at_or_after(ready));
        let edges = [self.latching, self.filtering].into_iter().flatten();
        let unlatched = self.unlatched_at.filter(|_| self.traits.has_internal_output);
        Ok(edges.map(|edge| kernel.cycle_of(edge, cx)).chain(starts).chain(unlatched).min())
    }

    /// Have the output without the latch take the comparison, if it is due by
    /// the cycle being processed.
    fn unlatched_pass(&mut self, cx: &BusCx) {
        if self.unlatched_at.is_some_and(|at| at <= cx.cycle) {
            (self.unlatched, self.unlatched_at) = (self.above, None);
        }
    }

    /// Pass the comparison on through the latch and the filter, up to the cycle
    /// being processed.
    fn pass_on(&mut self, kernel: Kernel, cx: &BusCx) {
        let Some(now) = kernel.now(cx) else { return };
        let due = |edge: Option<u64>| edge.filter(|&edge| edge <= now);
        // The filter sees what the latch held before the edge.
        if due(self.filtering).is_some_and(|at| self.latching.is_none_or(|next| at <= next)) {
            (self.out, self.filtering) = (self.latched, None);
        }
        if let Some(at) = due(self.latching) {
            (self.latched, self.latching) = (self.above, None);
            let periods = if self.fr & FLTEN != 0 { u64::from(self.fr >> 16) + 1 } else { 0 };
            self.filtering = if self.latched == self.out { None } else { Some(at + periods) };
        }
        if due(self.filtering).is_some() {
            (self.out, self.filtering) = (self.latched, None);
        }
    }

    /// The output, after POLARITY.
    fn output(&self) -> bool {
        self.out != (self.csr & POLARITY != 0)
    }

    fn drive_out(&mut self, cx: &mut BusCx) {
        let high = self.output();
        if self.driven != Some(high) {
            self.driven = Some(high);
            cx.drive(self.wiring.out, drive(high));
        }
        let Some(Inside { outputs, blanks }) = &self.wiring.inside else { return };
        let inside = if self.csr & INT_OUT_SEL != 0 { self.out } else { self.unlatched };
        let inside = inside != (self.csr & POLARITY != 0);
        let blank =
            ((self.csr & BLANKSEL) >> 12).checked_sub(1).map(|blank| blanks[blank as usize]);
        let is_blank = blank.is_some_and(|net| cx.nets.level(net) == Level::High);
        let levels = [inside, inside && !is_blank];
        for (driven, (&output, high)) in
            iter::zip(&mut self.driven_inside, iter::zip(outputs, levels))
        {
            if *driven != Some(high) {
                *driven = Some(high);
                cx.drive(output, drive(high));
            }
        }
    }

    // ---- registers ----

    /// The clock that RCC_CCIPR selects.
    fn kernel(&self, cx: &BusCx) -> Result<Kernel, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let kernel = match (shared.ccipr & COMPSEL[self.which] != 0, shared.lsc_is_lse) {
            (false, _) => Kernel::pclk(cx),
            (true, false) => Kernel::Lsi,
            (true, true) => Kernel::Lse,
        };
        if !kernel.is_running(cx) {
            return refused("enabling a comparator while the oscillator that clocks it is off");
        }
        Ok(kernel)
    }

    /// Tell the gate what closing it does to the comparator from now on.
    fn tell_gate(&self, cx: &mut BusCx) {
        let hold = match self.enabled.map(|enabled| enabled.kernel) {
            None => Hold::Idle,
            Some(Kernel::Lsi | Kernel::Lse) => Hold::Unstoppable(
                "stopping the clock of a comparator that is on, on the LSI or the LSE",
            ),
            Some(Kernel::Pclk { divider: 2.., .. }) => Hold::Unstoppable(
                "stopping the clock of a comparator that is on, with an APB prescaler above 1",
            ),
            Some(Kernel::Pclk { .. }) => Hold::Working("a comparator"),
        };
        gate::hold_tell(self.gate, hold, cx);
    }

    fn csr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !self.traits.bits[self.which] != 0 {
            return refused("a reserved bit of COMPx_CSR");
        }
        if self.traits.has_internal_output
            && (value & BLANKSEL) >> 12 > self.traits.blanks.len() as u32
        {
            return refused("a reserved value of COMPx_CSR's BLANKSEL");
        }
        let writable =
            if self.csr & LOCK != 0 { self.traits.unlocked[self.which] } else { !COMP_OUT };
        let value = self.csr & !writable | value & writable;
        let changed = self.csr ^ value;
        if changed & EN != 0 {
            let kernel = match self.enabled {
                Some(Enabled { kernel, .. }) => kernel,
                None => self.kernel(cx)?,
            };
            let on = value & EN != 0;
            kernel.hold(on, cx);
            self.enabled = on.then(|| Enabled { kernel, since: cx.time() });
            self.tell_gate(cx);
            (self.above, self.latched, self.out) = (false, false, false);
            (self.clear, self.latching, self.filtering) = (true, None, None);
            (self.unlatched, self.unlatched_at) = (false, None);
        }
        self.settings_set(value, self.ccsr, cx);
        Ok(())
    }

    fn ccsr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CCSR_BITS != 0 {
            return refused("a reserved bit of COMP_CCSR");
        }
        self.settings_set(self.csr, value, cx);
        Ok(())
    }

    /// Set COMPx_CSR and COMP_CCSR, and tell the other comparator.
    fn settings_set(&mut self, csr: u32, ccsr: u32, cx: &mut BusCx) {
        let before = self.settings();
        (self.csr, self.ccsr) = (csr, ccsr);
        let value = self.settings();
        let changed = before ^ value;
        if changed & self.traits.reference != 0 && value & self.traits.reference != 0 {
            self.reference_since = cx.time();
        }
        for (&bit, &driver) in iter::zip(self.traits.wired, &self.wiring.own) {
            if changed & bit != 0 {
                cx.drive(driver, drive(value & bit != 0));
            }
        }
    }

    /// Whether it has COMP_CCSR.
    fn has_ccsr(&self) -> bool {
        self.traits.has_internal_output && self.which == 0
    }

    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if size != Size::Word {
            return refused("an access to a comparator narrower than a word");
        }
        if !self.gate.is_on(cx) {
            return refused("a comparator with its clock disabled in RCC_APBENR2");
        }
        Ok(())
    }

    /// Whether an access with the clock off has no effect in any case, as the
    /// registers are 0 and `value`, which is written, is too.
    fn is_idle(&self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> bool {
        let zero = (self.csr, self.fr, self.ccsr, value) == (0, 0, 0, 0);
        let register = match addr - self.base {
            reg::CCSR => self.has_ccsr(),
            offset => matches!(offset, reg::CSR | reg::FR),
        };
        !self.gate.is_on(cx) && size == Size::Word && register && zero
    }

    /// COMP_OUT, which means nothing before the comparator has started.
    fn read_out(&self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some(enabled) = self.enabled {
            let ready = self.ready(enabled, (self.traits.inputs)(self, cx)?.started);
            if cx.time() < ready.latest {
                cx.report(Finding::busy(cx.time(), "a comparator that has not started yet"));
            }
        }
        let out = if self.traits.reads_before_polarity { self.out } else { self.output() };
        Ok(if out { COMP_OUT } else { 0 })
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_idle(addr, size, 0, cx) {
            return Ok(0);
        }
        self.check(size, cx)?;
        Ok(match addr - self.base {
            reg::CSR => self.csr | self.read_out(cx)?,
            reg::FR => self.fr,
            reg::CCSR if self.has_ccsr() => self.ccsr,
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
        if self.is_idle(addr, size, value, cx) {
            return Ok(());
        }
        self.check(size, cx)?;
        match addr - self.base {
            reg::CSR => self.csr_write(value, cx)?,
            reg::FR if value & !(FLTCNT | FLTEN) != 0 => {
                return refused("a reserved bit of COMPx_FR");
            }
            reg::FR => {
                if self.enabled.is_some() && value != self.fr {
                    return undefined("a change of COMPx_FR while the comparator is on");
                }
                self.fr = value;
            }
            reg::CCSR if self.has_ccsr() => self.ccsr_write(value, cx)?,
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let Some(enabled) = self.enabled.filter(|_| mode.is_some()) else { return Ok(false) };
        if matches!(enabled.kernel, Kernel::Pclk { .. }) {
            return refused("Stop mode while a comparator that is on has PCLK, which stops");
        }
        if cx.shared::<Shared>().deep_stop {
            return refused("Deep_stop mode with a comparator on");
        }
        if !cx.shared::<Shared>().low_power_regulator {
            return Ok(false);
        }
        if self.traits.needs_main_regulator && self.speed() == 0 {
            return undefined(
                "Stop mode on the low-power regulator with a comparator in high speed mode",
            );
        }
        let on_divider = self.traits.vrefbuf_needs_main_regulator
            && matches!(self.f031_minus(), Some(Input::Divider));
        if on_divider && self.common(cx) & VCSEL == 0 {
            return undefined(
                "Stop mode on the low-power regulator with a comparator on a part of VREFBUF",
            );
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.csr & LOCK != 0 {
            return refused("a reset by RCC_APBRSTR2 of a comparator that is locked");
        }
        if let Some(enabled) = self.enabled {
            enabled.kernel.hold(false, cx);
        }
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
