//! The analog-to-digital converter of the ATmega640 and ATmega48 families, and
//! its analog comparator.
//!
//! The converter is that of DS40002211A chapter 26: single-ended conversions of
//! ADC0 to ADC15, the bandgap reference and GND, and differential ones of the
//! pairs of table 26-4. The analog comparator of
//! chapter 25 shares its multiplexer: see [`crate::comparator`]. The sections
//! below are DS40002211A's.
//!
//! The ATmega328P and the ATmega168P have the same converter, by chapter 24 of
//! DS40002061B and of DS40002065A, but for its channels and references
//! ([`Kind`]). MUX3:0 select ADC0 to ADC7, a temperature sensor, the bandgap
//! reference or GND. ADC6 and ADC7 have pins on the 32-pin packages alone
//! (section 1.1.9), and float on the others. The internal reference is of 1.1
//! V. What the boards below show has been measured on the ATmega2560 alone.
//!
//! The ATmega32U4 has it too, by chapter 24 of Atmel-7766J, but for its
//! channels and references: ADC0, ADC1 and ADC4 to ADC13, the differential
//! pairs of its table 24-4, and an internal reference of 2.56 V. Timer/Counter4
//! triggers conversions as well. ADHSM only lifts the limit of the ADC's clock.
//! Its comparator has no AIN1, and so has the bandgap reference on the negative
//! input in its place. The datasheet says nothing about its temperature
//! sensor's voltage, so that a conversion of it is a fault.
//!
//! The ATtiny24A, 44A and 84A have it by chapter 16 of DS40002269A:
//!
//! - ADC0 to ADC7, a temperature sensor, the internal reference and GND, and
//!   the differential pairs of its table 16-5, whose gain is 1 or 20.
//! - VCC, AREF on PA0, or an internal reference of 1.1 V. AREF takes PA0 from
//!   its port (table 10-6). The internal one is not on the pin.
//! - BIN selects the bipolar mode of the differential channels. Without it
//!   their result is (VPOS - VNEG) · GAIN · 1024 / VREF, from 0 to 1023
//!   (section 16.11.2). A VPOS below VNEG is a fault then: it is "saturated to
//!   zero" by section 16.11.2, and "saturated to the voltage reference" by
//!   16.13.4.
//! - The next conversion after a write that changes REFS takes 25 cycles of the
//!   ADC's clock, as the first after ADEN does (section 16.13.1).
//! - The internal reference, as VREF or as the input, needs 1 ms to settle with
//!   the ADC enabled (table 16-4, note 2). A conversion that starts before that
//!   is a finding.
//! - Its temperature sensor is on straight lines through the codes of table
//!   16-2.
//!
//! The ATtiny25, 45 and 85 have that converter by chapter 17 of doc2586Q, with
//! these differences:
//!
//! - ADC0 to ADC3, VBG, GND and the temperature sensor, and the pairs
//!   ADC2-ADC2, ADC2-ADC3, ADC0-ADC0 and ADC0-ADC1 (table 17-4). IPR swaps the
//!   inputs of a pair (section 17.13.4).
//! - A second internal reference, of 2.56 V, which "requires a supply voltage
//!   of 3V" (table 17-3, note 1). Below that a conversion with it is a fault.
//!   REFS 111 puts it on PB0 for a bypass capacitor. The model does not, and
//!   faults if something else holds a voltage there.
//! - AREF or that capacitor takes PB0 from its port (section 10.3.1).
//! - Timer/Counter0's compare match B and the pin change interrupt trigger
//!   conversions, and nothing of Timer/Counter1's (table 17-6).
//! - DIDR0's bits are in another order.
//!
//! The ATtiny13A has it by chapter 14 of DS40002307A, with these differences
//! from the ATmega640 family's:
//!
//! - ADC0 to ADC3 are all its channels (table 14-3). There are no differential
//!   ones.
//! - VCC, or an internal reference of 1.1 V (table 14-2).
//! - The trigger sources, and DIDR0, are the ATtiny25 family's (table 14-5).
//!
//! The ATtiny48 and 88 have the ATmega328P's by chapter 17 of doc8008H, with
//! these differences:
//!
//! - ADC6 and ADC7 are port pins, with bits of DIDR0.
//! - AVCC, or an internal reference of 1.1 V, which REFS0 clear selects (table
//!   17-3). There is no AREF.
//! - The internal reference, as VREF or as the input, needs 1 ms to settle, as
//!   the ATtiny24A's does (table 17-4, note 2).
//! - The temperature sensor's codes are the ATtiny24A's (table 17-2).
//!
//! The ATtiny261A, 461A and 861A have the ATtiny25 family's by chapter 15 of
//! doc8197C, with these differences:
//!
//! - ADC0 to ADC10, the 1.1 V reference, GND and the temperature sensor, and
//!   the pairs of table 15-5. A pair has the gains 1 and 20, or with GSEL set 8
//!   and 32. The channels below 0x20 have 1 and 20 alone in the table, while
//!   section 15.13.4 has GSEL without limits, so that one with GSEL set is a
//!   fault.
//! - AREF, or the 2.56 V reference's capacitor, is on PA3, and REFS2 and MUX5
//!   are in ADCSRB.
//! - Timer/Counter1's overflow and the watchdog trigger conversions, and the
//!   pin change interrupt does not (table 15-6).
//! - The comparator has inputs of its own to select from: see
//!   [`crate::comparator`].
//!
//! The ATtiny828 has the ATtiny841's without the differential channels, by
//! chapter 15 of doc8371A: ADC0 to ADC27, the 1.1 V reference, GND, the
//! temperature sensor and VCC, against VCC or the reference (tables 51 and 52),
//! with the ATtiny841's timing. ADMUXB has MUX5 and REFS alone. Its trigger
//! sources are the ATmega328P's (table 54). Its one comparator selects its
//! inputs as the ATtiny841's first does.
//!
//! The ATtiny1634 has the ATtiny24A family's without the differential channels,
//! by chapter 19 of doc8303H, with these differences:
//!
//! - ADC0 to ADC11, GND, the 1.1 V reference and the temperature sensor (table
//!   19-4), whose codes are the ATtiny841's up to 85 °C (table 19-2).
//! - ADLAR is where the ATtiny841 has it, and ACME in ACSRB.
//! - AIN0, AIN1 and AREF have bits of DIDR0 (section 19.13.5).
//! - REFEN and ADC0EN of ADMUX, VDEN and VDPD of ADCSRB, and ACLP, ACCE and
//!   ACIRS of ACSRB are "reserved for QTouch, always write as zero". One is a
//!   fault.
//!
//! The ATtiny43U has the ATtiny24A family's without the differential channels,
//! by chapter 16 of doc8048C, with these differences:
//!
//! - ADC0 to ADC3, GND, the 1.1 V reference, half of VBAT and the temperature
//!   sensor (table 16-4), against VCC or the reference (table 16-3).
//! - While VBAT's channel is selected, with the ADC enabled, its divider loads
//!   the pin with 100 kΩ (table 16-4, note 2).
//! - A change of REFS does not make the next conversion a long one. The
//!   datasheet advises to discard it (section 16.6.2).
//! - Trigger sources are the compare matches and the overflows of its two
//!   timers, but for OCF0B (table 16-6).
//! - BS of ADCSRB tells whether the boost converter switches. The model does
//!   not have the converter, which stops with VBAT below VSTOP (section 8.2.1).
//!   BS is 0 then, and with another voltage there a read of ADCSRB is a fault.
//! - Bits 5 and 3 of ADCSRB are read-only by the table of section 16.13.4, and
//!   "will always read what was written" by its text. A one written there is a
//!   fault.
// TODO: measure on an ATtiny43U what those two bits read as.
//!
//! The ATtiny87 and 167 have the ATtiny24A family's by chapter 17 of
//! DS40002167A, with these differences:
//!
//! - ADC0 to ADC10, the temperature sensor, VBG, a quarter of AVCC and GND, and
//!   eight pairs with the gains 8 and 20 (table 17-5).
//! - AVCC, AREF on PA7 with AREFEN of AMISCR, or internal references of 1.1 V
//!   and 2.56 V, which REFS 01 and 11 select (table 17-4). AREFEN with one of
//!   those is not in the table, and faults.
//! - The chapter has no time for the internal references to settle, but for
//!   that of the bandgap reference.
//! - The codes of table 17-2 for the temperature sensor, of which the last is
//!   printed as "0c01B8". They are 1.2 and 1.9 LSB apart for each °C, against
//!   the "approximately 1 LSB / °C" of the text.
//! - Trigger sources are Timer/Counter1's and the watchdog (table 17-7).
//! - The comparator is another: see [`crate::comparator`].
//!
//! Not modelled of them, and a fault: the 100 µA that ISRCEN of AMISCR puts
//! out, and the internal reference on XREF with XREFEN, whose resistance the
//! datasheet does not give.
// TODO: measure on an ATtiny167 whether CKADC2 synchronises differential
// conversions, which DS40002167A does not name, and its temperature sensor.
//!
//! The ATtiny5 and 10 have one of 8 bits, by chapter 14 of DS40002060A:
//!
//! - ADC0 to ADC3 are all its channels (table 14-2), and VCC its only reference
//!   (section 14.6.2).
//! - The result is VIN · 256 / VCC, in ADCL alone (section 14.11), which a read
//!   does not lock.
//! - A conversion samples its input 3.5 cycles of the ADC's clock after it
//!   starts, and the first 16.5 (table 14-1).
//! - Trigger sources are Timer/Counter0's, its capture included, and the pin
//!   change interrupt (table 14-4).
//! - A clock of the ADC outside 50 to 200 kHz is a finding (table 17-8), and so
//!   is a conversion with VCC below 2.5 V (section 14.1).
//!
//! The ATtiny20 has the ATtiny1634's, by chapter 15 of doc8235F, with these
//! differences:
//!
//! - ADC0 to ADC7, GND, the 1.1 V reference and the temperature sensor (table
//!   15-4), whose codes are the ATtiny841's (table 15-2).
//! - VCC or the 1.1 V reference (table 15-3). There is no AREF.
//! - DIDR0 alone, whose ADC1D and ADC2D are for AIN0 and AIN1 too.
//!
//! The ATtiny40 has the ATtiny20's, by chapter 15 of doc8263B, but ADC0 to
//! ADC11, as the ATtiny1634 (table 15-4). ADC8D to ADC11D are in PORTCR
//! (`portcr.rs`).
//!
//! The ATtiny102 and 104 have one by chapter 19 of doc42505D:
//!
//! - ADC0 to ADC7 are all its channels (table 19-2).
//! - VCC, or internal references of 1.1 V, 2.2 V and 4.3 V (table 19-3). The
//!   datasheet does not say what VCC the last two need, and a conversion with
//!   VCC below its reference is a fault. It advises to discard the first result
//!   after a change of REFS (section 19.9), and gives no time for a reference
//!   to settle.
//! - The ATtiny841's timing (table 19-1), and the ATtiny10's trigger sources
//!   (table 19-5). ADLAR is bit 7 of ADCSRB.
//! - A clock of the ADC outside 50 to 1000 kHz is a finding (table 22-8).
//! - The comparator has an output: see [`crate::comparator`].
// TODO: measure on an ATtiny104 how long the first conversion takes, which is
// 26 cycles by table 19-1 and 29 in Microchip's simulator core, and its
// references with a low VCC.
//!
//! What their datasheets do not say is as on the ATmega2560: when differential
//! conversions start, which Microchip's simulator core for the ATtiny84A has as
//! the ATmega2560 does, and the cycles of the chip's clock around a conversion.
// TODO: measure on an ATtiny84A how long the conversion after a change of REFS
// takes, as Microchip's core has it take 13 cycles, what a negative difference
// gives without BIN, and whether REFS 10 puts the reference on PA0.
//!
//! The temperature sensor of the ATmega48 family reads the temperature that
//! [`Config::temperature`](crate::chip::Config::temperature) gives, its errors
//! included, on straight lines through the typical voltages of DS40002061B
//! table 24-2: "The voltage sensitivity is approximately 1 mV/°C and the
//! accuracy of the temperature measurement is +/- 10°C". It is read as the
//! input is sampled. Section 24.8 has the 1.1 V reference "must also be
//! selected", and single conversion mode. Anything else is a fault.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function converts and compares.
//!
//! The ADC runs on the chip's clock, so that it converts in ADC noise
//! reduction mode, which stops clkI/O. ADEN starts the prescaler, and the ADC's
//! clock is the chip's divided by 2 to 128, as ADPS selects (section 26.4,
//! figure 26-3). A conversion starts at a rising edge of it, takes 13 cycles of
//! it, the first after ADEN 25, and samples its input 1.5 or 13.5 cycles after
//! it starts (table 26-1). The CPU sees it end 2 cycles of its own clock after
//! the last edge: the result is in ADC, ADIF is set and ADSC reads as clear.
//! ADSC reads as set from its write to then. The interrupt is requested a cycle
//! later, as an ATmega2560 on an Elegoo Mega 2560 board has it
//! (`tests/firmware/adif.c` and `analog.c`).
//!
//! The datasheet does not say where the edges fall, nor how they meet the
//! CPU's. An Arduino Mega 2560 (`tests/firmware/analog.c`) has them half a
//! division after the write of ADEN, ADPS's division apart, and a conversion
//! start at the first at or after the write of ADSC: in the same cycle, if one
//! falls there.
//!
//! A conversion latches the channel and the reference as it starts (section
//! 26.5). The result is VIN × 1024 / VREF (section 26.7), rounded down and at
//! most 0x3FF, which section 26.5.2 gives for an input above VREF. VIN is the
//! voltage of the pin's net as the input is sampled, whatever its port does,
//! or 1.1V (VBG), or GND. A floating pin, or one at a voltage that nobody
//! knows, is a finding, and leaves the result without a defined value, which a
//! read of ADCL or ADCH reports.
//!
//! VREF is AVCC, on VCC's net, or the internal reference of 1.1 V or 2.56 V:
//! the parameters VINT1 and VINT2 of the chip's description. VBG is its
//! parameter VBG. These come from the bandgap reference, which is on while the
//! ADC is enabled, and always while the brown-out detector is (section 12.3.1).
//! A conversion that uses one and samples within tBG of ADEN, with the
//! detector disabled, is a finding: "the user must always allow the reference
//! to start up before the output from the [...] ADC is used".
//!
//! Free running mode, ADATE with ADTS clear, starts a conversion as the one
//! before it ends, while ADSC stays set (section 26.4). ADSC starts the first.
//!
//! With ADATE set and ADTS another source of table 26-6, the rising edge of
//! that source's interrupt flag resets the prescaler and starts a conversion,
//! with ADEN set and no conversion under way (section 26.3). An edge during a
//! conversion is ignored, and a flag still set as one ends starts no other.
//! Switching ADTS from a source whose flag is clear to one whose flag is set is
//! an edge too. The edge detector follows its source whatever ADATE is, so
//! that setting ADATE while the flag is set starts nothing.
//!
//! Each source drives a net of the chip that is high while its flag is set,
//! which the ADC follows. The ADC drives another to the source that ADTS
//! selects while ADATE is set, so that the others need not tell it of every
//! change of their flags. Once the selection changes, the ADC looks at the
//! source it selects a cycle later, which gives that source the time to say
//! what its flag is. The datasheet does not say how quickly it does.
//!
//! Reset, the prescaler's edges fall half a division later, as after
//! ADEN, so that the conversion samples its input 2 cycles of the ADC's clock
//! after the trigger and ends 13.5 after it, as table 26-1 has auto triggered
//! conversions. "Three additional CPU clock cycles are used for synchronization
//! logic" before it samples (section 26.4). The CPU sees the conversion start 3
//! cycles late too: from then ADSC reads as set. It sees it end a cycle later
//! than one that ADSC starts. Microchip's simulator core for the ATmega168P has
//! both, and so does an ATmega2560 on an Elegoo Mega 2560 board
//! (`tests/firmware/triggered.c`), which also has the trigger reset the
//! prescaler. A differential conversion that a trigger starts follows CKADC2,
//! which the reset does not reset: see `Regs::prescaler_reset`.
//!
//! On the board a rise of ADC0 reaches the conversion 9 cycles later than the
//! model has it sampled. The rise charges the sample and hold capacitor
//! through the multiplexer, which the model of the nets does not have, and
//! which can take that long: so the board does not say when it samples.
// TODO: measure on hardware when a triggered conversion samples, against one
// that ADSC starts.
//!
//! Once ADCL is read, conversions do not change ADC until ADCH is read, and
//! their results are lost. ADIF is set all the same (section 26.2). ADLAR
//! changes how ADCL and ADCH present the result at once.
//!
//! The interrupt is requested while ADIF and ADIE are set. Entering its
//! handler clears ADIF (section 26.8.3).
//!
//! In ADC noise reduction and idle mode the noise canceler starts a conversion
//! as the CPU halts, with the ADC enabled, in single conversion mode and not
//! busy (section 26.6). The ADC's interrupt wakes the chip. Section 26.6 asks
//! for ADIE too, but without it the Arduino Mega converts all the same. In
//! idle mode it starts one as well.
//!
//! The reference is AREF, AVCC or an internal one, as REFS selects (table
//! 26-3). AREF's voltage is that of its pin, and a pin that nothing is on, or
//! that has no known voltage, is a finding, with a result whose value is not
//! known. The internal references and AVCC are not put on AREF, as the chip
//! does, so that a source on AREF does not show them shorted.
//!
//! A differential conversion's result is (VPOS - VNEG) · GAIN · 512 / VREF,
//! from -512 to 511 in two's complement (section 26.7). The first since ADEN
//! takes 25 cycles of the ADC's clock, as a single ended one does (table
//! 26-1), and section 26.4.1 has such an "extended conversion" valid,
//! however it starts. All are synchronised to CKADC2, half the ADC's clock: the
//! first takes 25 to 27 cycles of it from the next edge, and the others 13 to
//! 15, as an ATmega2560 on an Elegoo Mega 2560 board has them: see
//! `Regs::differential_from`.
//! Free running mode works with them, at 14 cycles a conversion after the
//! first, as section 26.4.1 has it and the board does, though the note of
//! table 26-6 has it that free running mode "cannot be used for differential
//! channels".
//!
//! An ADC clock faster than the 1000 kHz of table 31-9 is a finding, and so is
//! one outside 50 to 200 kHz for a differential conversion (table 31-10).
//!
//! DIDR0 to DIDR3 disable the digital inputs of the pins (see
//! [`crate::didr`]).
//!
//! Not modelled, and a fault: the temperature sensor without a temperature for
//! it to read.
//!
//! ADSC written with ADEN clear does nothing, as on the Arduino Mega: it reads
//! as clear, and a later write of ADEN starts no conversion.
//!
//! What the datasheet leaves open is a fault too: a change of ADPS during a
//! conversion, a conversion of the reserved channels or with a reserved
//! reference, a reserved auto trigger source, an auto triggered differential
//! conversion but the first since ADEN, which section 26.4.1 has "not valid",
//! ADC noise reduction and idle mode with the ADC busy or auto triggered, and a
//! sleep mode that stops the chip's clock during a conversion or while INT0,
//! which wakes the chip, triggers one.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Rails};
use microsim_core::sim::{Measured, Time, first, join};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::comparator::{
    self, ACSR, ACSR1A, ACSR1B, ACSRB, Acsrb, Bandgap, Comparator, Compares, DIDR1, Inputs,
    Negative, Selection,
};
use crate::didr::{self, Didr};
use crate::layout::{Layout, ModelledRegister};
use crate::sleep::Mode;
use crate::{power, ulp_erratum};

/// Where DS40002167A section 17.11.7 has it. No other device's ADC has
/// anything there.
pub const AMISCR: u16 = 0x77;
pub const ADCL: u16 = 0x78;
pub const ADCH: u16 = 0x79;
pub const ADCSRA: u16 = 0x7A;
pub const ADCSRB: u16 = 0x7B;
pub const ADMUX: u16 = 0x7C;
pub const DIDR2: u16 = 0x7D;
pub const DIDR0: u16 = 0x7E;
/// Where doc8371A section 15.13.9 has it.
pub const DIDR3: u16 = 0xDF;
/// Where doc8495H chapter 28 has it. No other device's ADC has anything there.
pub const ADMUXB: u16 = 0x28;

// ADCSRA, section 26.8.3.
const ADEN: u8 = 1 << 7;
const ADSC: u8 = 1 << 6;
const ADATE: u8 = 1 << 5;
const ADIF: u8 = 1 << 4;
const ADIE: u8 = 1 << 3;
const ADPS: u8 = 0b111;

// ADCSRB, section 26.8.2. ACME is the analog comparator's (section 25.2.1).
const ACME: u8 = 1 << 6;
const MUX5: u8 = 1 << 3;
const ADTS: u8 = 0b111;

// ADCSRB of the ATmega32U4, Atmel-7766J section 24.9.4. Its table has MUX5 and
// ADTS3 as read-only, but the text has firmware select with them, and section
// 23.1.1 has MUX5 as R/W. They can be written, as the Arduino Leonardo's core
// does for its inputs A6 to A11.
const ADHSM_16U4: u8 = 1 << 7;
const MUX5_16U4: u8 = 1 << 5;
const ADTS_16U4: u8 = 0b1111;

// ADMUX, section 26.8.1.
const REFS_SHIFT: u8 = 6;
const ADLAR: u8 = 1 << 5;
const MUX: u8 = 0x1F;

/// The channels of MUX5:0 that are not pins (table 26-4).
const BANDGAP: u8 = 0b01_1110;
const GROUND: u8 = 0b01_1111;

/// The channels of the ATmega48 family's MUX3:0 that are not pins (DS40002061B
/// table 24-4).
const MUX3_0: u8 = 0x0F;

/// The highest bit of MUX3:0.
const MUX3: u8 = 1 << 3;
const TEMPERATURE_48: u8 = 0b1000;
const BANDGAP_48: u8 = 0b1110;
const GROUND_48: u8 = 0b1111;

/// The channel of the ATmega32U4's MUX5:0 that is its temperature sensor
/// (Atmel-7766J table 24-4).
const TEMPERATURE_16U4: u8 = 0b10_0111;

// ADCSRB of the ATtiny24A family, DS40002269A section 16.13.4, but for ACME and
// ADTS. Bits 5 and 3 are reserved, but R/W, and bit 3 "will always read as what
// was wrote there". Both do in Microchip's simulator core for the ATtiny84A.
const BIN: u8 = 1 << 7;
const ADLAR_24: u8 = 1 << 4;

/// ADMUX's MUX5:0 of the ATtiny24A family, and its channels that are neither
/// pins nor differential (DS40002269A table 16-4).
const MUX5_0: u8 = 0x3F;
const GROUND_24: u8 = 0b10_0000;
const INTERNAL_24: u8 = 0b10_0001;
const TEMPERATURE_24: u8 = 0b10_0010;

/// How long the internal reference of the ATtiny24A family takes to settle,
/// with the ADC enabled (DS40002269A table 16-4, note 2).
const SETTLING: Time = Time::from_ms(1);

// ADCSRB of the ATtiny25 family, but for BIN, ACME and ADTS (doc2586Q section
// 17.13.4).
const IPR_25: u8 = 1 << 5;

/// ADMUX's REFS2 and the channels of its MUX3:0 that are neither pins nor
/// differential on the ATtiny25 family (doc2586Q tables 17-3 and 17-4).
const REFS2_25: u8 = 1 << 4;
const BANDGAP_25: u8 = 0b1100;
const GROUND_25: u8 = 0b1101;
const RESERVED_25: u8 = 0b1110;
const TEMPERATURE_25: u8 = 0b1111;

// ADCSRB of the ATtiny261A family, but for BIN and ADTS (doc8197C section
// 15.13.4). MUX5 is where the ATmega2560 has it.
const GSEL_261: u8 = 1 << 6;
const REFS2_261: u8 = 1 << 4;

/// The channels of the ATtiny261A family's MUX5:0 that are neither pins nor
/// differential (doc8197C table 15-5).
const INTERNAL_261: u8 = 0b01_1110;
const GROUND_261: u8 = 0b01_1111;
const TEMPERATURE_261: u8 = 0b11_1111;

// ADCSRB of the ATtiny441 and 841, but for ADTS (doc8495H section 16.13.5).
const ADLAR_441: u8 = 1 << 3;

// Their ADMUXB (section 16.13.2). REFS2 has the reference on AREF's pin, and
// REFS1:0 select an internal one.
const REFS_441: u8 = 0b111 << REFS_441_SHIFT;
const REFS_441_SHIFT: u8 = 5;
const REFS2_441: u8 = 1 << 7;
const GSEL_441: u8 = 0b11;

/// The channels of their MUX5:0 that are neither pins nor differential (table
/// 16-3).
const TEMPERATURE_441: u8 = 0b00_1100;
const INTERNAL_441: u8 = 0b00_1101;
const GROUND_441: u8 = 0b00_1110;
const SUPPLY_441: u8 = 0b00_1111;

// The ATtiny828's ADMUXB (doc8371A section 15.13.2). REFS selects the internal
// reference in place of VCC.
const REFS_828: u8 = 1 << 5;
const MUX5_828: u8 = 1 << 0;

/// The channels of its MUX5:0 that are not pins, of which the last is VCC.
/// Those above are reserved (table 51).
const GROUND_828: u8 = 0b01_1100;
const INTERNAL_828: u8 = 0b01_1101;
const TEMPERATURE_828: u8 = 0b01_1110;
const SUPPLY_828: u8 = 0b01_1111;

/// The channels of the ATtiny1634's and the ATtiny40's MUX3:0 that are not
/// pins. The last is reserved (doc8303H table 19-4, doc8263B table 15-4).
const GROUND_1634: u8 = 0b1100;
const INTERNAL_1634: u8 = 0b1101;
const TEMPERATURE_1634: u8 = 0b1110;

// ADCSRB of the ATtiny87 and 167, but for BIN, ACME and ADTS (DS40002167A
// section 17.11.4).
const ACIR_167: u8 = 0b11 << ACIR_167_SHIFT;
const ACIR_167_SHIFT: u8 = 4;

// Their AMISCR (section 17.11.7).
const AREFEN: u8 = 1 << 2;
const XREFEN: u8 = 1 << 1;
const ISRCEN: u8 = 1 << 0;

/// The channels of their MUX4:0 that are neither pins nor differential
/// (DS40002167A table 17-5).
const TEMPERATURE_167: u8 = 0b0_1011;
const BANDGAP_167: u8 = 0b0_1100;
const QUARTER_167: u8 = 0b0_1101;
const GROUND_167: u8 = 0b0_1110;
const RESERVED_167: u8 = 0b0_1111;

// The bits of the ATtiny43U's ADCSRB that are reserved (doc8048C section
// 16.13.4). ADLAR is where the ATtiny24A has it.
const RESERVED_43: u8 = 1 << 5 | 1 << 3;

/// The channels of its MUX2:0 that are not pins (table 16-4). Its REFS is
/// REFS0, which selects the internal reference.
const MUX2_0: u8 = 0b111;
const GROUND_43: u8 = 0b100;
const INTERNAL_43: u8 = 0b101;
const BATTERY_43: u8 = 0b110;
const TEMPERATURE_43: u8 = 0b111;

/// The channels of the ATtiny20's MUX3:0 that are not pins. Those above are
/// reserved (doc8235F table 15-4).
const GROUND_20: u8 = 0b1000;
const INTERNAL_20: u8 = 0b1001;
const TEMPERATURE_20: u8 = 0b1010;

/// ADLAR in ADCSRB of the ATtiny102 and 104 (doc42505D section 19.15.3).
const ADLAR_102: u8 = 1 << 7;

/// The bits of the ATtiny1634's, 20's and 40's ADMUX and ADCSRB that are
/// reserved for QTouch: REFEN and ADC0EN, and VDEN and VDPD (doc8303H sections
/// 19.13.1 and 19.13.4, doc8235F and doc8263B sections 15.13.1 and 15.13.4).
const QTOUCH_ADMUX: u8 = 0b11 << 4;
const QTOUCH_ADCSRB: u8 = 0b11 << 6;

/// The supply that their references of 2.2 V and 4.096 V need (tables 25-5 and
/// 25-17).
const MIN_VCC_441: [f64; 2] = [2.3, 4.2];

/// The supply that the 2.56 V reference of the ATtiny25 and ATtiny261A families
/// needs (doc2586Q table 17-3, note 1, doc8197C table 15-4).
const MIN_VCC_256: f64 = 3.0;

/// The cycles of the chip's clock after a rise of CKADC2 by which a write of
/// ADSC is too late for it on the ATtiny24A family, as in Microchip's simulator
/// core for the ATtiny84A.
const CAUGHT_AFTER_24: u64 = 2;

/// The bit of the internal reference's REFS 10.
const REFS1: u8 = 1 << 7;
/// The bit that selects AREF, with REFS1 clear (DS40002269A table 16-3).
const REFS0: u8 = 1 << 6;

/// The cycles of the ADC's clock that a conversion takes, and the half cycles
/// from its start to the sample and hold (table 26-1). The first after ADEN
/// initialises the analog circuitry.
const TIMING: Timing = Timing {
    cycles: 13,
    sample_halves: 3,
    first_cycles: 25,
    first_sample_halves: 27,
    synchronising: 3,
};
/// Those of the ATtiny441 and 841 (doc8495H section 16.5 and table 16-1), and
/// of the ATtiny828 (doc8371A section 15.5 and table 49) and of the ATtiny102
/// and 104 (doc42505D table 19-1).
const TIMING_441: Timing = Timing {
    cycles: 15,
    sample_halves: 8,
    first_cycles: 26,
    first_sample_halves: 30,
    synchronising: 2,
};

/// Those of the ATtiny5 and 10 (DS40002060A table 14-1).
const TIMING_10: Timing = Timing { sample_halves: 7, first_sample_halves: 33, ..TIMING };

/// How long conversions take.
#[derive(Clone, Copy, Debug)]
struct Timing {
    cycles: u64,
    sample_halves: u64,
    first_cycles: u64,
    first_sample_halves: u64,
    /// The cycles of the chip's clock that an auto triggered conversion samples
    /// later than its cycles of the ADC's have it (section 26.4).
    synchronising: u64,
}

/// The cycles of the chip's clock from the last edge of a conversion to its
/// end as the CPU reads it in ADCSRA, and to its interrupt request, as an
/// ATmega2560 on an Elegoo Mega 2560 board has them (`tests/firmware/adif.c`
/// and `analog.c`).
const SEEN_AFTER: u64 = 2;
const REQUESTED_AFTER: u64 = 3;

/// The cycles of the chip's clock that a single ended auto triggered conversion
/// ends later than one that ADSC starts, as the CPU reads ADCSRA, as in
/// Microchip's simulator core for the ATmega168P and on an ATmega2560 on an
/// Elegoo Mega 2560 board (`tests/firmware/triggered.c`). A differential one,
/// which CKADC2 synchronises, does not on the board.
const TRIGGERED_LATER: u64 = 1;

/// The cycles of the chip's clock from the first edge of a conversion that a
/// trigger starts to ADSC reading as set, as in Microchip's simulator core for
/// the ATmega168P and on the board.
const ADSC_SET_AFTER: u64 = 3;

/// ADTS for INT0 (table 26-6), and for the pin change interrupt (doc2586Q table
/// 17-6).
const BY_INT0: u8 = 2;
const BY_PCINT_25: u8 = 6;
/// ADTS for the watchdog (doc8197C table 15-6).
const BY_WDT_261: u8 = 7;

/// The fastest clock of the ADC, table 31-9. Atmel-7766J gives none for the
/// ATmega32U4: section 24.4 has a clock "higher than 200kHz" lower the
/// resolution, and ADHSM allow "an increased ADC clock frequency", without
/// saying how far. The model has it as the ATmega2560's with ADHSM clear, and
/// no limit with it set.
// TODO: measure on an ATmega32U4 how fast a clock its ADC takes.
const MAX_HZ: u64 = 1_000_000;

/// The clock of the ADC for the differential channels, table 31-10. The
/// ATmega32U4's have it as well: "By default, the successive approximation
/// circuitry requires an input clock frequency between 50kHz and 200kHz to get
/// maximum resolution" (Atmel-7766J section 24.4).
const DIFFERENTIAL_HZ: std::ops::RangeInclusive<u64> = 50_000..=200_000;

/// The clock and the supply of the ATtiny5 and 10's ADC (DS40002060A table
/// 17-8 and section 14.1).
const HZ_10: std::ops::RangeInclusive<u64> = 50_000..=200_000;
const MIN_VCC_10: f64 = 2.5;

/// The clock of the ATtiny102 and 104's ADC (doc42505D table 22-8).
const HZ_102: std::ops::RangeInclusive<u64> = 50_000..=1_000_000;

/// What reads the pins and the result, in findings.
const BY: &str = "the ADC";

/// Which family's channels and references an ADC has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// ADC0 to ADC15, and references of 1.1 V and 2.56 V (DS40002211A tables
    /// 26-3 and 26-4).
    Atmega640,
    /// ADC0 to ADC7 and a temperature sensor, and a reference of 1.1 V
    /// (DS40002061B tables 24-3 and 24-4).
    Atmega48,
    /// ADC0, ADC1, ADC4 to ADC13 and a temperature sensor, and a reference of
    /// 2.56 V (Atmel-7766J tables 24-3 and 24-4).
    Atmega16u4,
    /// ADC0 to ADC7 and a temperature sensor, differential channels with a
    /// bipolar mode, and a reference of 1.1 V (DS40002269A tables 16-3 to
    /// 16-5).
    Attiny24,
    /// ADC0 to ADC3, and a reference of 1.1 V besides VCC (DS40002307A tables
    /// 14-2 and 14-3).
    Attiny13,
    /// ADC0 to ADC3 and a temperature sensor, differential channels with a
    /// bipolar mode and an input polarity reversal, and references of 1.1 V and
    /// 2.56 V (doc2586Q tables 17-3 and 17-4).
    Attiny25,
    /// ADC0 to ADC7 and a temperature sensor, and a reference of 1.1 V besides
    /// AVCC (doc8008H tables 17-3 and 17-4).
    Attiny48,
    /// ADC0 to ADC10 and a temperature sensor, differential channels with a
    /// bipolar mode and four gains, and references of 1.1 V and 2.56 V
    /// (doc8197C tables 15-4 and 15-5).
    Attiny261,
    /// ADC0 to ADC11 and a temperature sensor, differential channels with three
    /// gains, and references of 1.1 V, 2.2 V and 4.096 V (doc8495H tables 16-3
    /// to 16-5). It has two comparators.
    Attiny441,
    /// ADC0 to ADC27 and a temperature sensor, and a reference of 1.1 V besides
    /// VCC (doc8371A tables 51 and 52).
    Attiny828,
    /// ADC0 to ADC11 and a temperature sensor, and a reference of 1.1 V besides
    /// VCC and AREF (doc8303H tables 19-3 and 19-4).
    Attiny1634,
    /// ADC0 to ADC10 and a temperature sensor, differential channels with a
    /// bipolar mode, and references of 1.1 V and 2.56 V (DS40002167A tables
    /// 17-4 and 17-5).
    Attiny167,
    /// ADC0 to ADC3, VBAT and a temperature sensor, and a reference of 1.1 V
    /// besides VCC (doc8048C tables 16-3 and 16-4).
    Attiny43,
    /// ADC0 to ADC3 at 8 bits, against VCC (DS40002060A chapter 14).
    Attiny10,
    /// ADC0 to ADC7 and a temperature sensor, and a reference of 1.1 V besides
    /// VCC (doc8235F tables 15-3 and 15-4).
    Attiny20,
    /// ADC0 to ADC11 and a temperature sensor, and a reference of 1.1 V besides
    /// VCC (doc8263B tables 15-3 and 15-4).
    Attiny40,
    /// ADC0 to ADC7, and references of 1.1 V, 2.2 V and 4.3 V besides VCC
    /// (doc42505D tables 19-2 and 19-3).
    Attiny102,
}

impl Kind {
    /// How many channels there are up to the last that is a pin.
    pub fn pins(self) -> usize {
        match self {
            Kind::Attiny13 | Kind::Attiny25 | Kind::Attiny43 | Kind::Attiny10 => 4,
            Kind::Atmega640 => 16,
            Kind::Atmega48 | Kind::Attiny24 | Kind::Attiny48 | Kind::Attiny20 | Kind::Attiny102 => {
                8
            }
            Kind::Atmega16u4 => 14,
            Kind::Attiny261 | Kind::Attiny167 => 11,
            Kind::Attiny441 | Kind::Attiny1634 | Kind::Attiny40 => 12,
            Kind::Attiny828 => 28,
        }
    }

    /// Whether `channel` is a pin. The ATmega32U4 has no ADC2 and ADC3.
    pub fn has_pin(self, channel: usize) -> bool {
        channel < self.pins() && !(self == Kind::Atmega16u4 && matches!(channel, 2 | 3))
    }

    /// The flags that ADTS selects from 1 on (table 26-6, DS40002061B table
    /// 24-6, Atmel-7766J table 24-6).
    pub fn sources(self) -> &'static [&'static str] {
        match self {
            Kind::Atmega640
            | Kind::Atmega48
            | Kind::Attiny24
            | Kind::Attiny48
            | Kind::Attiny828
            | Kind::Attiny1634
            | Kind::Attiny20
            | Kind::Attiny40 => &SOURCES[..7],
            Kind::Atmega16u4 => &SOURCES,
            Kind::Attiny13 | Kind::Attiny25 => &SOURCES_25,
            Kind::Attiny261 => &SOURCES_261,
            Kind::Attiny441 => &SOURCES_441,
            Kind::Attiny167 => &SOURCES_167,
            Kind::Attiny43 => &SOURCES_43,
            Kind::Attiny10 | Kind::Attiny102 => &SOURCES_10,
        }
    }

    /// The registers the model implements.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Kind::Atmega640 | Kind::Atmega16u4 => &REGISTERS,
            Kind::Attiny441 => &REGISTERS_441,
            Kind::Attiny828 => &REGISTERS_828,
            Kind::Attiny1634 => &REGISTERS_1634,
            Kind::Attiny167 => &REGISTERS_167,
            Kind::Attiny10 => &REGISTERS_10,
            // Without DIDR2, the last.
            _ => &REGISTERS[..5],
        }
    }

    /// The bits of ADMUX that can be written.
    fn admux(self) -> u8 {
        match self {
            Kind::Atmega640
            | Kind::Atmega16u4
            | Kind::Attiny24
            | Kind::Attiny25
            | Kind::Attiny261
            | Kind::Attiny167 => 0xFF,
            Kind::Atmega48 => 0b1110_1111,
            Kind::Attiny48 => REFS0 | ADLAR | MUX3_0,
            Kind::Attiny13 => REFS0 | ADLAR | 0b11,
            Kind::Attiny441 => MUX5_0,
            Kind::Attiny828 => MUX,
            Kind::Attiny1634 => REFS1 | REFS0 | MUX3_0,
            Kind::Attiny43 => REFS0 | MUX2_0,
            Kind::Attiny10 => 0b11,
            Kind::Attiny20 | Kind::Attiny40 => REFS0 | MUX3_0,
            Kind::Attiny102 => REFS1 | REFS0 | MUX2_0,
        }
    }

    /// Whether it has ADMUXA and ADMUXB, in place of ADMUX.
    fn has_admuxb(self) -> bool {
        matches!(self, Kind::Attiny441 | Kind::Attiny828)
    }

    /// The bits of ADMUXB that can be written.
    fn admuxb(self) -> u8 {
        if self == Kind::Attiny828 { REFS_828 | MUX5_828 } else { REFS_441 | GSEL_441 }
    }

    /// The bits of ADCSRB that can be written.
    fn adcsrb(self) -> u8 {
        match self {
            Kind::Atmega640 => ACME | MUX5 | ADTS,
            Kind::Atmega48 | Kind::Attiny13 | Kind::Attiny48 => ACME | ADTS,
            Kind::Atmega16u4 => ADHSM_16U4 | ACME | MUX5_16U4 | ADTS_16U4,
            Kind::Attiny24 => 0xFF,
            Kind::Attiny25 => BIN | ACME | IPR_25 | ADTS,
            Kind::Attiny261 => BIN | GSEL_261 | REFS2_261 | MUX5 | ADTS,
            Kind::Attiny441
            | Kind::Attiny828
            | Kind::Attiny1634
            | Kind::Attiny20
            | Kind::Attiny40 => ADLAR_441 | ADTS,
            Kind::Attiny167 => BIN | ACME | ACIR_167 | ADTS,
            Kind::Attiny43 => ACME | ADLAR_24 | ADTS,
            Kind::Attiny10 => ADTS,
            Kind::Attiny102 => ADLAR_102 | ADTS,
        }
    }

    /// The bit MUX5 of ADCSRB, if it has one.
    fn mux5(self) -> u8 {
        match self {
            Kind::Atmega640 | Kind::Attiny261 => MUX5,
            Kind::Atmega16u4 => MUX5_16U4,
            _ => 0,
        }
    }

    /// The bits ADTS of ADCSRB.
    fn adts(self) -> u8 {
        match self {
            Kind::Atmega16u4 => ADTS_16U4,
            _ => ADTS,
        }
    }

    /// Whether it is one with a bipolar mode.
    pub fn is_bipolar(self) -> bool {
        matches!(self, Kind::Attiny24 | Kind::Attiny25 | Kind::Attiny261 | Kind::Attiny167)
    }

    /// Whether REFS 00 is VCC and 01 AREF on a pin of a port.
    fn has_refs_24(self) -> bool {
        self.is_bipolar() && self != Kind::Attiny167 || self == Kind::Attiny1634
    }

    /// Whether a change of REFS makes the next conversion a long one.
    fn has_long_after_refs(self) -> bool {
        self.has_refs_24() || matches!(self, Kind::Attiny167 | Kind::Attiny20 | Kind::Attiny40)
    }

    /// Whether ADMUX, ADCSRB and ACSRB have bits that are reserved for QTouch,
    /// and ACSRB has ACME.
    pub fn has_qtouch(self) -> bool {
        matches!(self, Kind::Attiny1634 | Kind::Attiny20 | Kind::Attiny40)
    }

    /// Whether AREF shares its pin with a port.
    pub fn has_aref_on_port(self) -> bool {
        self.has_refs_24() || matches!(self, Kind::Attiny441 | Kind::Attiny167)
    }

    /// Whether REFS2 selects between references of 1.1 V and 2.56 V, the latter
    /// also with a capacitor on AREF.
    fn has_refs2(self) -> bool {
        matches!(self, Kind::Attiny25 | Kind::Attiny261)
    }

    /// Whether its internal reference has to settle once it is selected.
    fn has_settling(self) -> bool {
        self.has_refs_24()
            || self.has_admuxb()
            || matches!(self, Kind::Attiny48 | Kind::Attiny43 | Kind::Attiny20 | Kind::Attiny40)
    }

    fn timing(self) -> Timing {
        match self {
            Kind::Attiny441 | Kind::Attiny828 | Kind::Attiny102 => TIMING_441,
            Kind::Attiny10 => TIMING_10,
            _ => TIMING,
        }
    }

    /// Whether CKADC2 synchronises its differential conversions. Doc8495H and
    /// DS40002167A do not name it, and give one conversion time for all
    /// channels.
    fn has_ckadc2(self) -> bool {
        !matches!(self, Kind::Attiny441 | Kind::Attiny167)
    }
}

/// The auto trigger sources, from ADTS 1 on. Those from 8 on are the
/// ATmega32U4's alone.
const SOURCES: [&str; 11] =
    ["ACI", "INTF0", "OCF0A", "TOV0", "OCF1B", "TOV1", "ICF1", "TOV4", "OCF4A", "OCF4B", "OCF4D"];

/// The auto trigger sources of the ATtiny25 family and the ATtiny13A (doc2586Q
/// table 17-6, DS40002307A table 14-5).
const SOURCES_25: [&str; 6] = ["ACI", "INTF0", "OCF0A", "TOV0", "OCF0B", "PCIF"];

/// The auto trigger sources of the ATtiny261A family (doc8197C table 15-6).
const SOURCES_261: [&str; 7] = ["ACI", "INTF0", "OCF0A", "TOV0", "OCF0B", "TOV1", "WDIF"];

/// The auto trigger sources of the ATtiny441 and 841 (doc8495H table 16-7).
const SOURCES_441: [&str; 7] = ["ACI", "INTF0", "OCF0A", "TOV0", "OCF1A", "TOV1", "ICF1"];

/// The auto trigger sources of the ATtiny87 and 167 (DS40002167A table 17-7).
const SOURCES_167: [&str; 7] = ["ACI", "INTF0", "OCF1A", "TOV1", "OCF1B", "ICF1", "WDIF"];

/// The auto trigger sources of the ATtiny43U (doc8048C table 16-6).
const SOURCES_43: [&str; 7] = ["ACI", "INTF0", "OCF0A", "TOV0", "OCF1A", "TOV1", "OCF1B"];

/// The auto trigger sources of the ATtiny5 and 10 (DS40002060A table 14-4), and
/// of the ATtiny102 and 104 (doc42505D table 19-5).
const SOURCES_10: [&str; 7] = ["ACI", "INTF0", "OCF0A", "TOV0", "OCF0B", "PCIF", "ICF0"];

const REGISTERS_10: [ModelledRegister; 5] = [
    ModelledRegister { name: "ADCL", bytes: &[ADCL], reset: Some(0) },
    ModelledRegister { name: "ADCSRA", bytes: &[ADCSRA], reset: Some(0) },
    ModelledRegister { name: "ADCSRB", bytes: &[ADCSRB], reset: Some(0) },
    ModelledRegister { name: "ADMUX", bytes: &[ADMUX], reset: Some(0) },
    ModelledRegister { name: "DIDR0", bytes: &[DIDR0], reset: Some(0) },
];

const REGISTERS_167: [ModelledRegister; 7] = [
    ModelledRegister { name: "ADC", bytes: &[ADCL, ADCH], reset: Some(0) },
    ModelledRegister { name: "ADCSRA", bytes: &[ADCSRA], reset: Some(0) },
    ModelledRegister { name: "ADCSRB", bytes: &[ADCSRB], reset: Some(0) },
    ModelledRegister { name: "ADMUX", bytes: &[ADMUX], reset: Some(0) },
    ModelledRegister { name: "AMISCR", bytes: &[AMISCR], reset: Some(0) },
    ModelledRegister { name: "DIDR0", bytes: &[DIDR0], reset: Some(0) },
    ModelledRegister { name: "DIDR1", bytes: &[DIDR1], reset: Some(0) },
];

const REGISTERS_441: [ModelledRegister; 7] = [
    ModelledRegister { name: "ADC", bytes: &[ADCL, ADCH], reset: Some(0) },
    ModelledRegister { name: "ADCSRA", bytes: &[ADCSRA], reset: Some(0) },
    ModelledRegister { name: "ADCSRB", bytes: &[ADCSRB], reset: Some(0) },
    ModelledRegister { name: "ADMUXA", bytes: &[ADMUX], reset: Some(0) },
    ModelledRegister { name: "ADMUXB", bytes: &[ADMUXB], reset: Some(0) },
    ModelledRegister { name: "DIDR0", bytes: &[DIDR0], reset: Some(0) },
    ModelledRegister { name: "DIDR1", bytes: &[DIDR1], reset: Some(0) },
];

const REGISTERS_828: [ModelledRegister; 9] = [
    ModelledRegister { name: "ADC", bytes: &[ADCL, ADCH], reset: Some(0) },
    ModelledRegister { name: "ADCSRA", bytes: &[ADCSRA], reset: Some(0) },
    ModelledRegister { name: "ADCSRB", bytes: &[ADCSRB], reset: Some(0) },
    ModelledRegister { name: "ADMUXA", bytes: &[ADMUX], reset: Some(0) },
    ModelledRegister { name: "ADMUXB", bytes: &[ADMUXB], reset: Some(0) },
    ModelledRegister { name: "DIDR0", bytes: &[DIDR0], reset: Some(0) },
    ModelledRegister { name: "DIDR1", bytes: &[DIDR1], reset: Some(0) },
    ModelledRegister { name: "DIDR2", bytes: &[DIDR2], reset: Some(0) },
    ModelledRegister { name: "DIDR3", bytes: &[DIDR3], reset: Some(0) },
];

const REGISTERS_1634: [ModelledRegister; 7] = [
    ModelledRegister { name: "ADC", bytes: &[ADCL, ADCH], reset: Some(0) },
    ModelledRegister { name: "ADCSRA", bytes: &[ADCSRA], reset: Some(0) },
    ModelledRegister { name: "ADCSRB", bytes: &[ADCSRB], reset: Some(0) },
    ModelledRegister { name: "ADMUX", bytes: &[ADMUX], reset: Some(0) },
    ModelledRegister { name: "DIDR0", bytes: &[DIDR0], reset: Some(0) },
    ModelledRegister { name: "DIDR1", bytes: &[DIDR1], reset: Some(0) },
    ModelledRegister { name: "DIDR2", bytes: &[DIDR2], reset: Some(0) },
];

const REGISTERS: [ModelledRegister; 6] = [
    ModelledRegister { name: "ADC", bytes: &[ADCL, ADCH], reset: Some(0) },
    ModelledRegister { name: "ADCSRA", bytes: &[ADCSRA], reset: Some(0) },
    ModelledRegister { name: "ADCSRB", bytes: &[ADCSRB], reset: Some(0) },
    ModelledRegister { name: "ADMUX", bytes: &[ADMUX], reset: Some(0) },
    ModelledRegister { name: "DIDR0", bytes: &[DIDR0], reset: Some(0) },
    ModelledRegister { name: "DIDR2", bytes: &[DIDR2], reset: Some(0) },
];

/// The nets the ADC converts and the comparator compares.
#[derive(Clone, Debug)]
pub struct Wires {
    /// The nets of ADC0 on.
    pub inputs: Vec<NetId>,
    /// The nets of AIN0, AIN1 and AIN2, of which every chip has the first, or
    /// of AIN00, AIN01, AIN10 and AIN11.
    pub ain: Vec<NetId>,
    /// The net of AREF, which is a net of its own where nothing is on the pin.
    pub aref: NetId,
    /// The driver of a net that is high while AREF takes its pin from the port,
    /// where they share one.
    pub aref_taken: Option<DriverId>,
    /// The comparator's crossing, which `Nets::crossing_add_movable`
    /// registered.
    pub crossing: InputId,
    /// The chip's rails, VCC and GND.
    pub rails: Rails,
    /// The nets of the auto trigger sources, [`Kind::sources`], each high while
    /// its source's flag is set.
    pub triggers: Vec<NetId>,
    /// The driver of the analog comparator's, the first.
    pub aci: DriverId,
    /// The drivers of the nets that are high while the ADC follows each
    /// source, but for the comparator, which is part of the ADC.
    pub selects: Vec<Option<DriverId>>,
    /// What DIDR0 to DIDR3 disable.
    pub didr: [didr::Bits; 4],
    /// The drivers through which Timer/Counter1 captures the comparator.
    pub capture: Option<comparator::Capture>,
    /// The crossing of the second comparator where there is one, and the
    /// drivers through which Timer/Counter2 captures it.
    pub second: Option<(InputId, Option<comparator::Capture>)>,
    /// The battery's pin, where there is one.
    pub battery: Option<Battery>,
    /// The driver of the net through which the comparator has its pin ACO,
    /// where there is one that the model drives.
    pub output: Option<DriverId>,
}

/// The pin of the battery that feeds the ATtiny43U's boost converter.
#[derive(Clone, Copy, Debug)]
pub struct Battery {
    /// The net of VBAT.
    pub net: NetId,
    /// The driver of VBAT whose pull-down is the ADC's voltage divider.
    pub divider: DriverId,
}

/// The resistance of that divider, from VBAT to ground (doc8048C table 16-4,
/// note 2).
pub const DIVIDER_OHMS: f64 = 100_000.0;

/// What a source of auto triggers is wired to.
#[derive(Clone, Copy, Debug)]
pub struct Trigger {
    /// The driver of the net that is high while its flag is set.
    pub driver: DriverId,
    /// The net that is high while the ADC follows it.
    pub selected: NetId,
}

/// The internal references, and the comparator's propagation delay, as the
/// chip's parameters have them for the run.
#[derive(Clone, Debug)]
pub struct References {
    /// The internal references that REFS 10 and 11 select, in volts, if they
    /// are not reserved, or REFS 010 and 110 on a chip with REFS2, or REFS1:0
    /// 01 to 11 on the ATtiny441 and the ATtiny102, or REFS 01 and 11 on the
    /// ATtiny167.
    pub internal: [Option<f64>; 3],
    /// VBG, on a chip that has it.
    pub bandgap: Option<Bandgap>,
    /// The temperature that the temperature sensor reads, in °C, if given.
    pub temperature: Option<Measured<f64>>,
    /// tACID.
    pub comparator_delay: Time,
    /// VSTOP, the voltage on VBAT below which the boost converter stops, where
    /// there is one, in volts.
    pub boost_stop: Option<f64>,
}

/// The reference a conversion compares its input with.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Reference {
    Aref,
    Avcc,
    /// An internal one, in volts.
    Internal(f64),
}

/// The input a conversion samples.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Input {
    /// ADC0 on.
    Pin(usize),
    /// The difference of two of ADC0 to ADC15, times `gain`.
    Differential {
        positive: usize,
        negative: usize,
        gain: f64,
    },
    Temperature,
    Bandgap,
    /// The internal reference.
    Internal,
    Ground,
    /// VCC.
    Supply,
    /// A quarter of AVCC.
    QuarterSupply,
    /// Half of VBAT.
    HalfBattery,
}

/// A conversion that is asked for.
#[derive(Clone, Copy, Debug)]
struct Request {
    /// The edge of the write of ADSC, of the CPU halting for the noise canceler
    /// or of the trigger.
    at: u64,
    triggered: bool,
}

/// What a conversion latches as it starts.
#[derive(Clone, Copy, Debug)]
struct Latched {
    input: Input,
    reference: Reference,
    /// The cycles of the chip's clock in one of the ADC's.
    division: u64,
    /// Whether it takes 25 cycles of the ADC's clock, as the first after ADEN
    /// does.
    long: bool,
    /// Whether CKADC2 synchronises it.
    synchronised: bool,
    /// Whether a differential one gives a result in two's complement.
    bipolar: bool,
}

/// The ADC's registers and the conversion under way.
#[derive(Clone, Debug)]
pub struct Regs {
    kind: Kind,
    layout: Layout,
    vector: u32,
    wires: Wires,
    comparator: Comparator,
    /// The second comparator, and what selects the inputs of the two, on the
    /// ATtiny441. The first selects those of the ATtiny828's only one.
    second: Option<Comparator>,
    selections: [Selection; 2],
    references: References,
    aden: bool,
    adate: bool,
    adif: bool,
    /// The edge from which a set ADIF requests the interrupt.
    requested_from: u64,
    adie: bool,
    adps: u8,
    adcsrb: u8,
    admux: u8,
    admuxb: u8,
    /// AREFEN of AMISCR.
    amiscr: u8,
    acsrb: Acsrb,
    /// The last result, if it has a defined value.
    result: Option<u16>,
    /// Whether ADCL was read and ADCH not since.
    locked: bool,
    /// The edge of the write that set ADEN, while it is set.
    enabled_at: Option<u64>,
    /// The edge from which the prescaler counts, while ADEN is set: that of
    /// the write of ADEN, or of the last trigger since.
    prescaler_from: Option<u64>,
    /// Whether CKADC2 is high from `prescaler_from`, and whether it rose
    /// there, at a trigger's reset of the prescaler.
    ckadc2_high: bool,
    ckadc2_rose: bool,
    /// Whether the auto trigger source was high when last looked at.
    trigger_high: bool,
    /// The edge at which to look at a newly selected source, and whether the
    /// switch to it can be an edge, as from another source with ADATE set.
    settling: Option<(u64, bool)>,
    /// Whether a conversion has initialised the analog circuitry since then.
    initialised: bool,
    /// Whether REFS has changed since the last conversion started, on a chip
    /// where that makes the next a long one.
    refs_changed: bool,
    /// Since when the internal reference is in use, with the ADC enabled, on a
    /// chip where it has to settle.
    internal_since: Option<Time>,
    /// The conversion that is asked for and has not started yet.
    requested: Option<Request>,
    /// Whether a conversion is under way.
    converting: bool,
    /// DIDR0 to DIDR3.
    didr: [Didr; 4],
    /// The first cycle in which ADSC reads as set for a conversion.
    adsc_from: u64,
    /// How often ADEN has been cleared, which ends a conversion.
    disabled: u64,
    /// Whether ACME with MUX3 turns the multiplexer off, and whether it has.
    multiplexer_fails: bool,
    multiplexer_off: bool,
}

pub type Adc = Async<Regs>;

/// The ADC of `kind` with its registers and the comparator's where a device has
/// them, its interrupt at `vector` and the comparators' at `comparators`,
/// converting and comparing `wires` against `references`. With
/// `multiplexer_fails` it has the erratum of `Regs::multiplexer_follow`.
pub fn placed(
    kind: Kind,
    layout: Layout,
    vector: u32,
    (comparator, second): (u32, Option<u32>),
    wires: Wires,
    references: References,
    multiplexer_fails: bool,
) -> Adc {
    let compared = comparator::Wires { crossing: wires.crossing, gnd: wires.rails.gnd };
    let (aci, capture, output) = (wires.aci, wires.capture, wires.output);
    let second = second.zip(wires.second).map(|(vector, (crossing, capture))| {
        let compared = comparator::Wires { crossing, gnd: wires.rails.gnd };
        Comparator::new(vector, compared, references.bandgap, references.comparator_delay)
            .with_capture(capture)
            .with_acd()
    });
    let didr = wires.didr.map(Didr::new);
    let regs = Regs {
        kind,
        layout,
        vector,
        wires,
        comparator: Comparator::new(
            comparator,
            compared,
            references.bandgap,
            references.comparator_delay,
        )
        .with_trigger(aci)
        .with_capture(capture)
        .with_acme(kind == Kind::Attiny261)
        .with_acirs(kind == Kind::Attiny167)
        .with_output(output),
        second,
        selections: [Selection::default(); 2],
        references,
        aden: false,
        adate: false,
        adif: false,
        requested_from: 0,
        adie: false,
        adps: 0,
        adcsrb: 0,
        admux: 0,
        admuxb: 0,
        amiscr: 0,
        acsrb: Acsrb::default(),
        result: Some(0),
        locked: false,
        enabled_at: None,
        prescaler_from: None,
        ckadc2_high: false,
        ckadc2_rose: false,
        trigger_high: false,
        settling: None,
        initialised: false,
        refs_changed: false,
        internal_since: None,
        requested: None,
        converting: false,
        adsc_from: 0,
        didr,
        disabled: 0,
        multiplexer_fails,
        multiplexer_off: false,
    };
    Async::new(regs, behaviour)
}

/// Convert, and compare.
async fn behaviour(cx: Cx<Regs>) {
    cx.access(|regs, bus| {
        regs.didr.iter().for_each(|didr| didr.start(bus));
        if matches!(regs.kind, Kind::Attiny13 | Kind::Attiny25 | Kind::Attiny261) {
            didr::interrupts_undecided(bus);
        }
        if matches!(regs.kind, Kind::Attiny10 | Kind::Attiny102) {
            didr::external_interrupts_keep(bus);
        }
        regs.aref_take(bus);
        regs.divider_follow(bus);
    });
    let second = async {
        if cx.regs(|regs| regs.second.is_some()) {
            comparator::behaviour(&cx, 1).await;
        }
    };
    join(converter(&cx), join(comparator::behaviour(&cx, 0), second)).await;
}

/// Wait for a conversion to be asked for, by a write or a trigger, and
/// convert.
async fn converter(cx: &Cx<Regs>) {
    loop {
        let (request, trigger, settling) = cx.access(|regs, bus| {
            regs.trigger_follow(bus);
            let request = regs.requested.map(|request| (request, regs.disabled));
            (request, regs.trigger(), regs.settling.map(|(at, _)| at))
        });
        let Some((request, disabled)) = request else {
            let waits = [
                Some(cx.written()),
                trigger.map(|net| cx.changed(net)),
                settling.map(|at| cx.until(at)),
            ];
            first(waits.into_iter().flatten()).await;
            continue;
        };
        if let Err(fault) = convert(cx, request, disabled).await {
            return cx.fault(fault);
        }
    }
}

/// Convert as `request` asks, and on in free running mode, until the ADC is
/// disabled, which it has been `disabled` times before.
async fn convert(cx: &Cx<Regs>, request: Request, disabled: u64) -> Result<(), PeripheralFault> {
    let (mut at, mut triggered) = (request.at, request.triggered);
    loop {
        let mut start = cx.regs(|regs| regs.edge_from(at));
        if !reach(cx, start, disabled).await {
            return Ok(());
        }
        let latched = cx.access(|regs, bus| regs.begin(triggered, bus))?;
        let timing = cx.regs(|regs| regs.kind.timing());
        let synchronising = if triggered { timing.synchronising } else { 0 };
        let later = if triggered && !latched.synchronised { TRIGGERED_LATER } else { 0 };
        if latched.synchronised {
            start = cx.regs(|regs| regs.differential_from(at, triggered));
            if !reach(cx, start, disabled).await {
                return Ok(());
            }
        }
        let (halves, cycles) = if latched.long {
            (timing.first_sample_halves, timing.first_cycles)
        } else {
            (timing.sample_halves, timing.cycles)
        };
        let sample = start + halves * latched.division / 2 + synchronising;
        if !reach(cx, sample, disabled).await {
            return Ok(());
        }
        let code = cx.access(|regs, bus| regs.sample(latched, bus))?;
        let end = start + cycles * latched.division;
        if !reach(cx, end + SEEN_AFTER + later, disabled).await {
            return Ok(());
        }
        let requested = end + REQUESTED_AFTER + later;
        let more = cx.regs(|regs| regs.complete(code, requested));
        // Wake as the interrupt is requested.
        if !reach(cx, requested, disabled).await || !more {
            return Ok(());
        }
        (at, triggered) = (end, false);
    }
}

/// Wait until the edge `cycle`. Returns whether the ADC is still enabled, as
/// it was after being disabled `disabled` times.
async fn reach(cx: &Cx<Regs>, cycle: u64, disabled: u64) -> bool {
    loop {
        if cx.regs(|regs| regs.disabled) != disabled {
            return false;
        }
        if cx.now() >= cycle {
            return true;
        }
        first([cx.until(cycle), cx.written()]).await;
    }
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The code of `volts` against `reference`, by section 26.7.
///
/// Atmel-7766J section 24.8 has VIN · 1023 / VREF for the ATmega32U4, but also
/// that 0x3FF "represents the selected reference voltage minus one LSB", and
/// section 24.7.4 that the ADC converts "in 2^n steps". Both of those take
/// 1024, as the other chips' formula does, and so does the model.
// TODO: measure on an ATmega32U4 where the ADC's codes change.
fn code(volts: f64, reference: f64) -> u16 {
    (volts * 1024.0 / reference).floor().clamp(0.0, 1023.0) as u16
}

/// The code of a differential input of `volts`, after the gain, against
/// `reference`, by section 26.7: from -512 to 511, in two's complement.
fn differential_code(volts: f64, reference: f64) -> u16 {
    let code = (volts * 512.0 / reference).floor().clamp(-512.0, 511.0) as i16;
    code as u16 & 0x3FF
}

/// The code of a differential input of `volts`, after the gain, against
/// `reference`, in the unipolar mode of the ATtiny24A and ATtiny25 families
/// (DS40002269A section 16.11.2, doc2586Q section 17.11.2).
fn unipolar_code(volts: f64, reference: f64) -> Result<u16, PeripheralFault> {
    if volts < 0.0 {
        return undefined(
            "a differential ADC conversion of a negative voltage in unipolar mode (ADCSRB BIN)",
        );
    }
    Ok(code(volts, reference))
}

/// The differential input of the ATtiny24A family's channel `mux`, MUX5:0
/// (DS40002269A table 16-5). MUX0 selects the gain, and MUX5 swaps the inputs
/// of a pair.
fn differential_24(mux: u8) -> Input {
    let pair = match mux & 0b01_1110 {
        0b00_1000 => (0, 1),
        0b00_1010 => (0, 3),
        0b00_1100 => (1, 2),
        0b00_1110 => (1, 3),
        0b01_0000 => (2, 3),
        0b01_0010 => (3, 4),
        0b01_0100 => (3, 5),
        0b01_0110 => (3, 6),
        0b01_1000 => (3, 7),
        0b01_1010 => (4, 5),
        0b01_1100 => (5, 6),
        0b01_1110 => (6, 7),
        // For offset calibration, with MUX5 set. ADC0's has a gain of 1 alone.
        0b00_0010 => return Input::Differential { positive: 0, negative: 0, gain: 1.0 },
        0b00_0100 => (3, 3),
        _ => (7, 7),
    };
    let (positive, negative) = if mux & 1 << 5 == 0 { pair } else { (pair.1, pair.0) };
    Input::Differential { positive, negative, gain: if mux & 1 == 0 { 1.0 } else { 20.0 } }
}

/// The differential input of the ATtiny25 family's channel `mux`, MUX3:0
/// (doc2586Q table 17-4), or that of the inputs swapped if `reversed`. MUX0
/// selects the gain.
fn differential_25(mux: u8, reversed: bool) -> Input {
    let pair = match mux & 0b1110 {
        0b0100 => (2, 2),
        0b0110 => (2, 3),
        0b1000 => (0, 0),
        _ => (0, 1),
    };
    let (positive, negative) = if reversed { (pair.1, pair.0) } else { pair };
    Input::Differential { positive, negative, gain: if mux & 1 == 0 { 1.0 } else { 20.0 } }
}

/// The differential input of the ATtiny261A family's channel `mux`, MUX5:0
/// (doc8197C table 15-5), with the higher gains if `gsel`.
fn differential_261(mux: u8, gsel: bool) -> Result<Input, PeripheralFault> {
    let (low, high) = if gsel { (8.0, 32.0) } else { (1.0, 20.0) };
    #[expect(clippy::match_same_arms, reason = "the arms are in the order of the table")]
    let (positive, negative, gain) = match mux {
        0x0B..=0x1D if gsel => {
            return undefined(
                "an ADC conversion with GSEL set of a channel whose table has no gain of 8 or 32 \
                 (ADCSRB GSEL, MUX5:0 below 0x20)",
            );
        }
        0x0B => (0, 1, high),
        0x0C => (0, 1, low),
        0x0D => (1, 1, high),
        0x0E => (2, 1, high),
        0x0F => (2, 1, low),
        0x10 => (2, 3, low),
        0x11 => (3, 3, high),
        0x12 => (4, 3, high),
        0x13 => (4, 3, low),
        0x14 => (4, 5, high),
        0x15 => (4, 5, low),
        0x16 => (5, 5, high),
        0x17 => (6, 5, high),
        0x18 => (6, 5, low),
        0x19 => (8, 9, high),
        0x1A => (8, 9, low),
        0x1B => (9, 9, high),
        0x1C => (10, 9, high),
        0x1D => (10, 9, low),
        0x3A => (1, 1, high),
        0x3B => (2, 2, high),
        0x3C => (4, 4, high),
        0x3D => (5, 5, high),
        0x3E => (6, 6, high),
        // Each pair has two channels, of which MUX0 selects the lower gain.
        _ => {
            let (positive, negative) = match mux >> 1 & 0xF {
                0 => (0, 1),
                1 => (1, 0),
                2 => (1, 2),
                3 => (2, 1),
                4 => (2, 0),
                5 => (0, 2),
                6 => (4, 5),
                7 => (5, 4),
                8 => (5, 6),
                9 => (6, 5),
                10 => (6, 4),
                11 => (4, 6),
                _ => (0, 0),
            };
            (positive, negative, if mux & 1 == 0 { high } else { low })
        }
    };
    Ok(Input::Differential { positive, negative, gain })
}

/// The ATtiny24A, ATtiny25, ATtiny48 and ATtiny261A families' typical result
/// for their temperature sensor at `celsius`: 230 at -40 °C, 300 at 25 °C and
/// 370 at 85 °C (DS40002269A table 16-2, doc2586Q table 17-2, doc8008H table
/// 17-2, doc8197C table 15-2). The voltage is in the middle of the code,
/// against 1.1 V.
fn sensor_volts_24(celsius: f64) -> f64 {
    let above = celsius - 25.0;
    let code = 300.0 + above * 70.0 / if above < 0.0 { 65.0 } else { 60.0 };
    (code + 0.5) * 1.1 / 1024.0
}

/// The differential input of the channels 0b01000 to 0b11101 of MUX4:0
/// (table 26-4), of ADC0 to ADC7, or of ADC8 to ADC15 with MUX5, which adds
/// `offset`.
fn differential(mux: u8, offset: usize) -> Input {
    let (positive, negative, gain) = match mux {
        // Gain 10 and 200, of ADC0 and ADC1 against ADC0, and of ADC2 and
        // ADC3 against ADC2.
        0x08..=0x0F => {
            let negative = usize::from(mux & 0b100) >> 1;
            let gain = if mux & 0b10 == 0 { 10.0 } else { 200.0 };
            (negative + usize::from(mux & 1), negative, gain)
        }
        0x10..=0x17 => (usize::from(mux - 0x10), 1, 1.0),
        _ => (usize::from(mux - 0x18), 2, 1.0),
    };
    Input::Differential { positive: positive + offset, negative: negative + offset, gain }
}

/// The temperature sensor's typical voltage at `celsius`: DS40002061B and
/// DS40002065A table 24-2 have 242 mV at -45 °C, 314 mV at 25 °C and 380 mV at
/// 85 °C.
fn sensor_volts(celsius: f64) -> f64 {
    let above = celsius - 25.0;
    0.314 + above * if above < 0.0 { 0.072 / 70.0 } else { 0.066 / 60.0 }
}

/// The differential input of the ATtiny441 and 841's channel `mux`, MUX5:0,
/// with the gain that `gsel` selects (doc8495H tables 16-3 and 16-5).
fn differential_441(mux: u8, gsel: u8) -> Result<Input, PeripheralFault> {
    const PAIRS: [(usize, usize); 16] = [
        (0, 1),
        (0, 3),
        (1, 2),
        (1, 3),
        (2, 3),
        (3, 4),
        (3, 5),
        (3, 6),
        (3, 7),
        (4, 5),
        (4, 6),
        (4, 7),
        (5, 6),
        (5, 7),
        (6, 7),
        (8, 9),
    ];
    let index = usize::from(mux & 0xF);
    let (positive, negative) = match (mux >> 4, index) {
        (0b01, _) => PAIRS[index],
        (0b11, _) => (PAIRS[index].1, PAIRS[index].0),
        (_, 0..=9) => (index, index),
        (_, 10..=13) => (index / 2 + 5, 8 + index % 2),
        _ => return undefined("an ADC conversion of a reserved channel (MUX5:0)"),
    };
    let gain = match gsel {
        0 => 1.0,
        1 => 20.0,
        2 => 100.0,
        _ => return undefined("a reserved gain of the ADC (GSEL)"),
    };
    Ok(Input::Differential { positive, negative, gain })
}

/// The input of the ATtiny87 and 167's channel `mux`, MUX4:0 (DS40002167A table
/// 17-5).
fn input_167(mux: u8) -> Result<Input, PeripheralFault> {
    const PAIRS: [(usize, usize); 8] =
        [(0, 1), (1, 2), (2, 3), (4, 5), (5, 6), (6, 7), (8, 9), (9, 10)];
    Ok(match mux {
        0..=10 => Input::Pin(mux.into()),
        TEMPERATURE_167 => Input::Temperature,
        BANDGAP_167 => Input::Bandgap,
        QUARTER_167 => Input::QuarterSupply,
        GROUND_167 => Input::Ground,
        RESERVED_167 => return undefined("an ADC conversion of a reserved channel (MUX4:0)"),
        _ => {
            let (positive, negative) = PAIRS[usize::from(mux >> 1 & 0b111)];
            Input::Differential { positive, negative, gain: if mux & 1 == 0 { 8.0 } else { 20.0 } }
        }
    })
}

/// The ATtiny87 and 167's typical result for their temperature sensor at
/// `celsius`: 246 at -40 °C, 324 at 25 °C and 440 at 85 °C (DS40002167A table
/// 17-2). The voltage is in the middle of the code, against 1.1 V.
fn sensor_volts_167(celsius: f64) -> f64 {
    let above = celsius - 25.0;
    let code = 324.0 + above * if above < 0.0 { 78.0 / 65.0 } else { 116.0 / 60.0 };
    (code + 0.5) * 1.1 / 1024.0
}

/// The ATtiny441, 841, 828, 20 and 40's typical result for their temperature
/// sensor at `celsius`: 235 at -40 °C, 300 at 25 °C and 360 at 85 °C (doc8495H
/// table 16-2, doc8371A table 50, doc8235F table 15-2, doc8263B table 15-2).
/// The voltage is in the middle of the code, against 1.1 V.
fn sensor_volts_441(celsius: f64) -> f64 {
    (275.0 + celsius + 0.5) * 1.1 / 1024.0
}

/// The ATtiny1634's typical result for its temperature sensor at `celsius`, as
/// [`sensor_volts_441`], but 375 at 105 °C (doc8303H table 19-2).
fn sensor_volts_1634(celsius: f64) -> f64 {
    let above = (celsius - 85.0).max(0.0);
    sensor_volts_441(celsius - above / 4.0)
}

impl Regs {
    /// Whether a conversion is asked for or under way.
    fn busy(&self) -> bool {
        self.requested.is_some() || self.converting
    }

    /// ACME, of ADCSRB, ACSRA or ACSRB.
    fn acme(&self) -> bool {
        match self.kind {
            Kind::Attiny261 => self.comparator.acme(),
            Kind::Attiny441 | Kind::Attiny828 => {
                (0..2).any(|index| self.selections[index].is_multiplexed(index, false))
            }
            kind if kind.has_qtouch() => self.selections[0].acme(),
            _ => self.adcsrb & ACME != 0,
        }
    }

    /// REFS2, where there is one.
    fn refs2(&self) -> bool {
        match self.kind {
            Kind::Attiny25 => self.admux & REFS2_25 != 0,
            Kind::Attiny261 => self.adcsrb & REFS2_261 != 0,
            _ => false,
        }
    }

    /// REFS1:0 as ADMUX has them, and REFS2, or ADMUXB.
    fn refs(&self) -> (u8, bool) {
        if self.kind.has_admuxb() {
            return (self.admuxb, false);
        }
        (self.admux & (REFS1 | REFS0), self.refs2())
    }

    /// ADCSRB's ADTS.
    fn adts(&self) -> u8 {
        self.adcsrb & self.kind.adts()
    }

    /// Whether the result is left adjusted, ADLAR.
    fn adlar(&self) -> bool {
        match self.kind {
            Kind::Attiny24 | Kind::Attiny43 => self.adcsrb & ADLAR_24 != 0,
            Kind::Attiny441
            | Kind::Attiny828
            | Kind::Attiny1634
            | Kind::Attiny20
            | Kind::Attiny40 => self.adcsrb & ADLAR_441 != 0,
            Kind::Attiny102 => self.adcsrb & ADLAR_102 != 0,
            _ => self.admux & ADLAR != 0,
        }
    }

    /// The reference that REFS selects.
    fn reference(&self) -> Result<Reference, PeripheralFault> {
        let internal = |which: usize| match self.references.internal[which] {
            Some(volts) => Ok(Reference::Internal(volts)),
            None => undefined("a reserved reference of the ADC (REFS)"),
        };
        if self.kind == Kind::Attiny441 {
            return match (self.admuxb & REFS_441) >> REFS_441_SHIFT {
                0b000 => Ok(Reference::Avcc),
                0b100 => Ok(Reference::Aref),
                refs => internal(usize::from(refs & 0b11) - 1),
            };
        }
        if self.kind == Kind::Attiny828 {
            return if self.admuxb & REFS_828 == 0 { Ok(Reference::Avcc) } else { internal(0) };
        }
        if self.kind == Kind::Attiny102 {
            return match usize::from(self.admux >> REFS_SHIFT).checked_sub(1) {
                None => Ok(Reference::Avcc),
                Some(which) => internal(which),
            };
        }
        if self.kind == Kind::Attiny167 {
            return match (self.admux & (REFS1 | REFS0), self.amiscr & AREFEN != 0) {
                (0 | REFS1, false) => Ok(Reference::Avcc),
                (0 | REFS1, true) => Ok(Reference::Aref),
                (refs, false) => internal(usize::from(refs & REFS1 != 0)),
                _ => undefined("an internal reference of the ADC with AREF enabled (REFS, AREFEN)"),
            };
        }
        if self.kind.has_refs2() && self.admux & REFS1 != 0 {
            return match (self.refs2(), self.admux & REFS0 != 0) {
                (false, true) => undefined("a reserved reference of the ADC (REFS)"),
                (refs2, _) => internal(usize::from(refs2)),
            };
        }
        match (self.kind, self.admux >> REFS_SHIFT) {
            (kind, 0) if kind.has_refs_24() => Ok(Reference::Avcc),
            (
                Kind::Attiny13 | Kind::Attiny43 | Kind::Attiny10 | Kind::Attiny20 | Kind::Attiny40,
                0,
            ) => Ok(Reference::Avcc),
            (Kind::Attiny13 | Kind::Attiny43 | Kind::Attiny20 | Kind::Attiny40, _)
            | (Kind::Attiny48, 0) => internal(0),
            (_, 0) => Ok(Reference::Aref),
            (kind, 1) if kind.has_refs_24() => Ok(Reference::Aref),
            (_, 1) => Ok(Reference::Avcc),
            (_, refs) => internal(usize::from(refs & 1)),
        }
    }

    /// Whether REFS selects the 2.56 V reference of a chip that has one of 1.1
    /// V too.
    fn is_256(&self) -> bool {
        match self.kind {
            Kind::Attiny167 => self.refs().0 == REFS1 | REFS0,
            _ => self.admux & REFS1 != 0 && self.refs2(),
        }
    }

    /// Whether the internal reference is in use and has to settle.
    fn internal_settles(&self) -> bool {
        let refs = self.admux & (REFS1 | REFS0);
        self.aden
            && match self.kind {
                Kind::Attiny24 => refs == REFS1 || self.admux & MUX5_0 == INTERNAL_24,
                Kind::Attiny25 => refs & REFS1 != 0 || self.admux & MUX3_0 == BANDGAP_25,
                Kind::Attiny261 => refs & REFS1 != 0 || self.channel() == INTERNAL_261,
                Kind::Attiny48 => refs == 0 || self.admux & MUX3_0 == BANDGAP_48,
                Kind::Attiny441 => self.internal_441().is_some() || self.admux == INTERNAL_441,
                Kind::Attiny828 => self.internal_441().is_some() || self.channel() == INTERNAL_828,
                Kind::Attiny1634 => refs == REFS1 || self.admux & MUX3_0 == INTERNAL_1634,
                Kind::Attiny43 => refs == REFS0 || self.admux & MUX2_0 == INTERNAL_43,
                Kind::Attiny20 => refs == REFS0 || self.admux & MUX3_0 == INTERNAL_20,
                Kind::Attiny40 => refs == REFS0 || self.admux & MUX3_0 == INTERNAL_1634,
                _ => false,
            }
    }

    /// Which internal reference ADMUXB's REFS selects, if any.
    fn internal_441(&self) -> Option<usize> {
        if self.kind == Kind::Attiny828 {
            return (self.admuxb & REFS_828 != 0).then_some(0);
        }
        usize::from((self.admuxb & REFS_441) >> REFS_441_SHIFT & 0b11).checked_sub(1)
    }

    /// Whether an internal reference is on AREF's pin, for a capacitor.
    fn is_bypassed(&self) -> bool {
        if self.kind == Kind::Attiny441 {
            return self.admuxb & REFS2_441 != 0 && self.internal_441().is_some();
        }
        self.refs() == (REFS1 | REFS0, true)
    }

    /// Note since when the internal reference settles, after a write.
    fn internal_follow(&mut self, cx: &BusCx) {
        let since = self.internal_since.unwrap_or_else(|| cx.time());
        self.internal_since = self.internal_settles().then_some(since);
    }

    /// Take AREF's pin from its port while REFS0 is set, or leave it: PUOE,
    /// DDOE and PVOE of DS40002269A table 10-6. "Pullup and output driver are
    /// disabled on PB0 when the pin is used as an external reference or
    /// Internal Voltage Reference with external capacitor" (doc2586Q section
    /// 10.3.1). On the ATtiny441 it is REFS2 (doc8495H tables 10-4 and 16-4),
    /// and on the ATtiny167 AREFEN (DS40002167A section 9.3.3).
    fn aref_take(&self, cx: &mut BusCx) {
        if let Some(driver) = self.wires.aref_taken {
            let taken = match self.kind {
                Kind::Attiny441 => self.admuxb & REFS2_441 != 0,
                Kind::Attiny167 => self.amiscr & AREFEN != 0,
                _ => self.admux & REFS0 != 0,
            };
            cx.drive(driver, if taken { Drive::High } else { Drive::Low });
        }
    }

    /// Have the divider of VBAT load the pin while its channel is selected. The
    /// selections "will not go into effect until ADEN is set" (doc8048C section
    /// 16.3).
    fn divider_follow(&self, cx: &mut BusCx) {
        if let Some(Battery { divider, .. }) = self.wires.battery {
            let selected = self.aden && self.admux & MUX2_0 == BATTERY_43;
            cx.drive(divider, if selected { Drive::PullDown } else { Drive::HighZ });
        }
    }

    /// Check that BS of ADCSRB is 0, that the boost converter does not switch.
    /// It does not with VBAT below VSTOP, and the model has no converter to
    /// tell otherwise.
    fn boost_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Some((battery, stop)) = self.wires.battery.zip(self.references.boost_stop) else {
            return Ok(());
        };
        match cx.nets.voltage(battery.net, self.wires.rails.gnd) {
            Some(volts) if volts < stop => Ok(()),
            _ => unmodelled(
                "the boost converter, whose status is in ADCSRB (BS), unless VBAT is held below \
                 its shutdown voltage",
            ),
        }
    }

    fn admux_write(&mut self, value: u8, cx: &mut BusCx) {
        let (before, channel) = (self.refs(), self.admux);
        self.admux = value & self.kind.admux();
        // Doc8495H table 16-1, note 1.
        self.refs_changed |= self.kind == Kind::Attiny441 && self.admux != channel;
        self.refs_follow(before, cx);
        self.multiplexer_follow(cx);
    }

    /// Turn the multiplexer off or on again, in a chip with the erratum of
    /// DS80000855C section 2.4.1: "If the ACME [...] bit in ADCSRB is set while
    /// MUX3 in ADMUX is '1' [...], all MUXs are turned off until the ACME bit
    /// is cleared." It does not say whether setting MUX3 after ACME does so
    /// too. The model takes it to.
    // TODO: measure on hardware whether it does.
    fn multiplexer_follow(&mut self, cx: &mut BusCx) {
        let was_off = self.multiplexer_off;
        let fails = self.multiplexer_fails && self.acme();
        self.multiplexer_off = fails && (was_off || self.admux & MUX3 != 0);
        if self.multiplexer_off && !was_off {
            let (kind, time) = (FindingKind::Erratum, cx.time());
            let by = "the analog multiplexer, which ACME with MUX3 set turns off (ADCSRB, ADMUX)";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
    }

    fn admuxb_write(&mut self, value: u8, cx: &mut BusCx) {
        let (before, internal) = (self.refs(), self.internal_441());
        self.admuxb = value & self.kind.admuxb();
        self.refs_changed |= self.refs() != before;
        if self.internal_441() != internal {
            // The other internal reference settles anew.
            self.internal_since = None;
        }
        self.refs_follow(self.refs(), cx);
    }

    /// Follow a write of the registers that select the reference and the
    /// channel, before which REFS2:0 were `before`.
    fn refs_follow(&mut self, before: (u8, bool), cx: &mut BusCx) {
        let refs = self.refs();
        self.refs_changed |= self.kind.has_long_after_refs() && refs != before;
        if refs.0 & REFS1 != 0 && refs.1 != before.1 {
            // The other internal reference settles anew.
            self.internal_since = None;
        }
        self.internal_follow(cx);
        self.aref_take(cx);
        self.divider_follow(cx);
    }

    /// ADCSRB's MUX5, or the ATtiny828's ADMUXB's, with ADMUX's MUX4:0.
    fn channel(&self) -> u8 {
        let mux5 = match self.kind {
            Kind::Attiny828 => self.admuxb & MUX5_828 != 0,
            kind => self.adcsrb & kind.mux5() != 0,
        };
        u8::from(mux5) << 5 | self.admux & MUX
    }

    /// Whether the ADC is in free running mode (table 26-6).
    fn free_running(&self) -> bool {
        self.aden && self.adate && self.adts() == 0
    }

    /// The cycles of the chip's clock in one of the ADC's, as ADPS selects
    /// (table 26-5).
    fn division(&self) -> u64 {
        1 << self.adps.max(1)
    }

    /// The first rising edge of the ADC's clock at or after the edge `cycle`.
    /// They fall half a division after the prescaler starts, a division apart.
    fn edge_from(&self, cycle: u64) -> u64 {
        let division = self.division();
        let first =
            self.prescaler_from.expect("a conversion is asked for with ADEN set") + division / 2;
        first + cycle.saturating_sub(first).div_ceil(division) * division
    }

    /// The edge at which a differential conversion starts, as asked for at the
    /// edge `cycle`, by a trigger if `triggered`: the first rising edge of the
    /// ADC's clock after the first rising edge of CKADC2 after `cycle`, or at
    /// it for a rise at the trigger's reset of the prescaler.
    ///
    /// Section 26.4.1 has differential conversions "synchronized to the
    /// internal clock CKADC2 equal to half the ADC clock", taking 13 cycles of
    /// the ADC's clock from the next if CKADC2 is low then, and 14 if it is
    /// high, as all but the first in free running mode do. It does not say when
    /// CKADC2 is high, nor what becomes of the first since ADEN. An ATmega2560
    /// on an Elegoo Mega 2560 board, with ADPS 7, has CKADC2 rise two cycles of
    /// the ADC's clock apart from the write of ADEN, half a cycle before a
    /// rising edge of the ADC's clock, and first two cycles after ADEN:
    ///
    /// - The first conversion since ADEN
    ///   (`tests/firmware/first-differential.c`) ends at the same cycle for a
    ///   write of ADSC from 0, with ADEN, to 252 cycles after ADEN, and two
    ///   cycles of the ADC's clock later for one from 268 to 316. It takes 25
    ///   cycles from its start, as a single ended one does.
    /// - Later ones (`tests/firmware/analog-edges.c`) end at the same cycle for
    ///   a write from 3627 to 3837 cycles after ADEN, and two cycles later for
    ///   one from 3857 to 3867.
    ///
    /// So a write of ADSC in the half cycle up to a rise takes 15 cycles from
    /// the next edge. The board does not show what a write in the cycle of a
    /// rise does but with ADEN, which waits for the next. The model has every
    /// write do so.
    ///
    /// On the ATtiny84A, Microchip's simulator core has a write catch a rise in
    /// its own cycle, or in the one before it.
    ///
    /// CKADC2 toggles at each falling edge of the ADC's clock, which the
    /// rises above have half a cycle after a rising one. A trigger's reset of
    /// the prescaler does not reset it, but drops the ADC's clock, and so
    /// toggles CKADC2 if the clock is high: see `Regs::prescaler_reset`.
    fn differential_from(&self, cycle: u64, triggered: bool) -> u64 {
        let division = self.division();
        let from = self.prescaler_from.expect("a conversion is asked for with ADEN set");
        if triggered && self.ckadc2_rose && cycle == from {
            return from + division / 2;
        }
        // CKADC2 is high after the kth fall since `from` if it is from then
        // and k is even, or it is not and k is odd.
        let caught = if self.kind.is_bipolar() && !triggered { CAUGHT_AFTER_24 } else { 0 };
        let mut falls = cycle.saturating_sub(from + caught) / division + 1;
        if self.ckadc2_high == (falls % 2 == 1) {
            falls += 1;
        }
        from + falls * division + division / 2
    }

    /// Reset the prescaler at the edge `cycle`, as a trigger does (section
    /// 26.4), and follow CKADC2 through it.
    ///
    /// The first differential conversion since ADEN that Timer/Counter1's
    /// compare match B triggers, on an ATmega2560 on an Elegoo Mega 2560 board
    /// with ADPS 7 (`tests/firmware/triggered.c`), ends at one of three cycles,
    /// a cycle of the ADC's clock apart, after the trigger. Which one depends
    /// on the trigger's phase in a period of CKADC2 from ADEN: the latest in
    /// one quarter, the earliest in the next but one, and the one between in
    /// the other half. So CKADC2 runs on from ADEN through the reset, which
    /// toggles it with the ADC's clock high, and a rise there starts the
    /// conversion at the first rising edge of the clock after the reset.
    fn prescaler_reset(&mut self, cycle: u64) {
        let division = self.division();
        let from = self.prescaler_from.expect("a trigger is followed with ADEN set");
        let since = cycle - from;
        let mut high = self.ckadc2_high ^ (since / division % 2 == 1);
        let clock_high = since % division >= division / 2;
        if clock_high {
            high = !high;
        }
        let toggled = clock_high || since > 0 && since.is_multiple_of(division);
        (self.prescaler_from, self.ckadc2_high) = (Some(cycle), high);
        self.ckadc2_rose = toggled && high;
    }

    /// The input that the multiplexer selects for a conversion.
    fn input(&self) -> Result<Input, PeripheralFault> {
        match self.kind {
            Kind::Atmega640 => self.input_640(),
            Kind::Atmega48 | Kind::Attiny48 => match self.admux & MUX3_0 {
                channel @ 0..=7 => Ok(Input::Pin(channel.into())),
                TEMPERATURE_48 => Ok(Input::Temperature),
                BANDGAP_48 => Ok(Input::Bandgap),
                GROUND_48 => Ok(Input::Ground),
                _ => undefined("an ADC conversion of a reserved channel (MUX3:0)"),
            },
            Kind::Atmega16u4 => self.input_16u4(),
            Kind::Attiny13 | Kind::Attiny10 => Ok(Input::Pin(usize::from(self.admux & 0b11))),
            Kind::Attiny102 => Ok(Input::Pin(usize::from(self.admux & MUX2_0))),
            Kind::Attiny24 => Ok(match self.admux & MUX5_0 {
                channel @ 0..=7 => Input::Pin(channel.into()),
                GROUND_24 => Input::Ground,
                INTERNAL_24 => Input::Internal,
                TEMPERATURE_24 => Input::Temperature,
                channel => differential_24(channel),
            }),
            Kind::Attiny25 => match self.admux & MUX3_0 {
                channel @ 0..=3 => Ok(Input::Pin(channel.into())),
                BANDGAP_25 => Ok(Input::Bandgap),
                GROUND_25 => Ok(Input::Ground),
                TEMPERATURE_25 => Ok(Input::Temperature),
                RESERVED_25 => undefined("an ADC conversion of a reserved channel (MUX3:0)"),
                channel => Ok(differential_25(channel, self.adcsrb & IPR_25 != 0)),
            },
            Kind::Attiny261 => match self.channel() {
                channel @ 0..=10 => Ok(Input::Pin(channel.into())),
                INTERNAL_261 => Ok(Input::Internal),
                GROUND_261 => Ok(Input::Ground),
                TEMPERATURE_261 => Ok(Input::Temperature),
                channel => differential_261(channel, self.adcsrb & GSEL_261 != 0),
            },
            Kind::Attiny441 => match self.admux {
                channel @ 0..=11 => Ok(Input::Pin(channel.into())),
                TEMPERATURE_441 => Ok(Input::Temperature),
                INTERNAL_441 => Ok(Input::Internal),
                GROUND_441 => Ok(Input::Ground),
                SUPPLY_441 => Ok(Input::Supply),
                channel => differential_441(channel, self.admuxb & GSEL_441),
            },
            Kind::Attiny828 => match self.channel() {
                channel @ 0..=27 => Ok(Input::Pin(channel.into())),
                GROUND_828 => Ok(Input::Ground),
                INTERNAL_828 => Ok(Input::Internal),
                TEMPERATURE_828 => Ok(Input::Temperature),
                SUPPLY_828 => Ok(Input::Supply),
                _ => undefined("an ADC conversion of a reserved channel (MUX5:0)"),
            },
            Kind::Attiny1634 | Kind::Attiny40 => match self.admux & MUX3_0 {
                channel @ 0..=11 => Ok(Input::Pin(channel.into())),
                GROUND_1634 => Ok(Input::Ground),
                INTERNAL_1634 => Ok(Input::Internal),
                TEMPERATURE_1634 => Ok(Input::Temperature),
                _ => undefined("an ADC conversion of a reserved channel (MUX3:0)"),
            },
            Kind::Attiny20 => match self.admux & MUX3_0 {
                channel @ 0..=7 => Ok(Input::Pin(channel.into())),
                GROUND_20 => Ok(Input::Ground),
                INTERNAL_20 => Ok(Input::Internal),
                TEMPERATURE_20 => Ok(Input::Temperature),
                _ => undefined("an ADC conversion of a reserved channel (MUX3:0)"),
            },
            Kind::Attiny167 => input_167(self.channel()),
            Kind::Attiny43 => Ok(match self.admux & MUX2_0 {
                GROUND_43 => Input::Ground,
                INTERNAL_43 => Input::Internal,
                BATTERY_43 => Input::HalfBattery,
                TEMPERATURE_43 => Input::Temperature,
                channel => Input::Pin(channel.into()),
            }),
        }
    }

    /// The channels of table 26-4.
    fn input_640(&self) -> Result<Input, PeripheralFault> {
        let channel = self.channel();
        match channel {
            0..=7 => Ok(Input::Pin(channel.into())),
            0x20..=0x27 => Ok(Input::Pin(usize::from(channel) - 0x18)),
            BANDGAP => Ok(Input::Bandgap),
            GROUND => Ok(Input::Ground),
            0x3E | 0x3F => undefined("an ADC conversion of a reserved channel (MUX5:0)"),
            0x08..=0x1D => Ok(differential(channel, 0)),
            _ => Ok(differential(channel & MUX, 8)),
        }
    }

    /// The channels of Atmel-7766J table 24-4.
    fn input_16u4(&self) -> Result<Input, PeripheralFault> {
        let channel = self.channel();
        // ADC4 to ADC7, which MUX1:0 select.
        let high = 4 + usize::from(channel & 0b11);
        let (positive, negative, gain) = match channel {
            0 | 1 | 4..=7 => return Ok(Input::Pin(channel.into())),
            0x20..=0x25 => return Ok(Input::Pin(usize::from(channel) - 0x18)),
            BANDGAP => return Ok(Input::Bandgap),
            GROUND => return Ok(Input::Ground),
            TEMPERATURE_16U4 => {
                return unmodelled(
                    "the ATmega32U4's temperature sensor, whose voltage its datasheet does not \
                     give (MUX5:0)",
                );
            }
            0x09 => (1, 0, 10.0),
            0x0B => (1, 0, 200.0),
            0x10 => (0, 1, 1.0),
            0x14..=0x17 => (high, 1, 1.0),
            0x26 => (1, 0, 40.0),
            0x28..=0x2B => (high, 0, 10.0),
            0x2C..=0x2F => (high, 1, 10.0),
            0x30..=0x33 => (high, 0, 40.0),
            0x34..=0x37 => (high, 1, 40.0),
            0x38..=0x3B => (high, 0, 200.0),
            0x3C..=0x3F => (high, 1, 200.0),
            _ => return undefined("an ADC conversion of a reserved channel (MUX5:0)"),
        };
        Ok(Input::Differential { positive, negative, gain })
    }

    /// Check that VCC is enough for `reference`, which REFS selects, and that
    /// nothing else holds the pin of its capacitor.
    fn reference_check(&self, reference: Reference, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.is_256() && self.vcc(cx)? < MIN_VCC_256 {
            return undefined("the ADC's 2.56 V reference with VCC below 3 V (REFS)");
        }
        if let Some(which @ 1..) = self.internal_441()
            && self.vcc(cx)? < MIN_VCC_441[which - 1]
        {
            return undefined(
                "the ADC's 2.2 V reference with VCC below 2.3 V, or that of 4.096 V with VCC \
                 below 4.2 V (REFS)",
            );
        }
        if self.kind == Kind::Attiny102
            && let Reference::Internal(volts) = reference
            && self.vcc(cx)? < volts
        {
            return undefined("an internal reference of the ADC above VCC (REFS)");
        }
        if self.is_bypassed() && cx.nets.voltage(self.wires.aref, self.wires.rails.gnd).is_some() {
            return undefined(
                "an internal reference of the ADC on a pin that something else holds at a voltage \
                 (REFS)",
            );
        }
        Ok(())
    }

    /// Start a conversion: latch its channel and reference.
    fn begin(&mut self, triggered: bool, cx: &mut BusCx) -> Result<Latched, PeripheralFault> {
        let input = self.input()?;
        let reference = self.reference()?;
        if input == Input::Temperature {
            if !matches!(reference, Reference::Internal(_))
                || self.is_256()
                || self.internal_441().is_some_and(|which| which != 0)
            {
                return undefined(
                    "the ADC's temperature sensor without the 1.1 V reference (REFS)",
                );
            }
            if self.adate {
                return undefined("the ADC's temperature sensor with auto triggering (ADATE)");
            }
        }
        self.reference_check(reference, cx)?;
        if self.kind == Kind::Attiny10 && self.vcc(cx)? < MIN_VCC_10 {
            let (kind, time) = (FindingKind::SupplyRange, cx.time());
            let (net, by) = (Some(self.wires.rails.vcc), "an ADC conversion, below 2.5 V");
            cx.report(Finding { kind, net, time, by, component: () });
        }
        let first = !self.initialised;
        if self.internal_since.is_some_and(|since| cx.time() < since + SETTLING) {
            let (kind, time) = (FindingKind::SetupTime, cx.time());
            let by = "an ADC conversion within 1 ms of selecting the internal reference";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        let differential = matches!(input, Input::Differential { .. });
        let synchronised = differential && self.kind.has_ckadc2();
        if synchronised && !first && triggered && !self.kind.is_bipolar() {
            // Section 26.4.1: "When Auto Triggering is used, the ADC prescaler
            // is reset before the conversion is started. Since the stage is
            // dependent of a stable ADC clock prior to the conversion, this
            // conversion will not be valid."
            return undefined(
                "an auto triggered differential conversion of the ADC but the first since ADEN \
                 (ADATE)",
            );
        }
        let division = self.division();
        let hz = cx.clock.nominal_hz() / division;
        let high_speed = self.kind == Kind::Atmega16u4 && self.adcsrb & ADHSM_16U4 != 0;
        let by = match () {
            () if self.kind == Kind::Attiny10 => {
                (!HZ_10.contains(&hz)).then_some("the ADC's clock, outside 50 to 200 kHz")
            }
            () if self.kind == Kind::Attiny102 => {
                (!HZ_102.contains(&hz)).then_some("the ADC's clock, outside 50 to 1000 kHz")
            }
            () if hz > MAX_HZ && !high_speed => Some("the ADC's clock, above 1000 kHz"),
            () if synchronised && !DIFFERENTIAL_HZ.contains(&hz) => {
                Some("the ADC's clock for a differential channel, outside 50 to 200 kHz")
            }
            () => None,
        };
        if let Some(by) = by {
            let (kind, time) = (FindingKind::ClockFrequency, cx.time());
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        self.requested = None;
        self.converting = true;
        self.initialised = true;
        // Doc8495H table 16-1, note 1, has a change of channel, reference or
        // gain make the next conversion a first one "When gain amplifier is
        // active", which the model has it be for the differential channels.
        let changed = std::mem::take(&mut self.refs_changed);
        let long = first || changed && (differential || !self.kind.has_admuxb());
        let bipolar = !self.kind.is_bipolar() || self.adcsrb & BIN != 0;
        Ok(Latched { input, reference, division, long, synchronised, bipolar })
    }

    /// Sample the input of a conversion and convert it, to a code if the
    /// voltage is known.
    fn sample(&self, latched: Latched, cx: &mut BusCx) -> Result<Option<u16>, PeripheralFault> {
        if self.multiplexer_off {
            return Ok(None);
        }
        let references = &self.references;
        let reference = match latched.reference {
            Reference::Aref => match self.aref(cx) {
                Some(volts) => volts,
                None => return Ok(None),
            },
            Reference::Avcc => self.vcc(cx)?,
            Reference::Internal(volts) => volts,
        };
        let internal = matches!(latched.reference, Reference::Internal(_));
        // The ATtinys' has to settle for longer than tBG.
        let settles = self.kind.has_settling();
        if (internal || latched.input == Input::Bandgap) && !settles {
            self.bandgap_check("an ADC conversion with the bandgap reference within tBG", cx);
        }
        let volts = match latched.input {
            Input::Pin(pin) => self.pin(pin, cx),
            Input::Differential { positive, negative, gain } => {
                let (positive, negative) = (self.pin(positive, cx), self.pin(negative, cx));
                let volts = positive.zip(negative).map(|(p, n)| (p - n) * gain);
                return match volts {
                    Some(volts) if latched.bipolar => Ok(Some(differential_code(volts, reference))),
                    Some(volts) => unipolar_code(volts, reference).map(Some),
                    None => Ok(None),
                };
            }
            Input::Temperature => {
                let temperature = references.temperature.as_ref();
                let Some(celsius) = temperature.and_then(|given| cx.measure(given, cx.time()))
                else {
                    return unmodelled(
                        "the ADC's temperature sensor without a temperature for it to read \
                         (Config::temperature)",
                    );
                };
                Some(match self.kind {
                    Kind::Atmega48 => sensor_volts(celsius),
                    Kind::Attiny441 | Kind::Attiny828 | Kind::Attiny20 | Kind::Attiny40 => {
                        sensor_volts_441(celsius)
                    }
                    Kind::Attiny1634 => sensor_volts_1634(celsius),
                    Kind::Attiny167 => sensor_volts_167(celsius),
                    _ => sensor_volts_24(celsius),
                })
            }
            Input::Bandgap => references.bandgap.map(|bandgap| bandgap.volts),
            Input::Internal => references.internal[0],
            Input::Ground => Some(0.0),
            Input::Supply => Some(self.vcc(cx)?),
            Input::QuarterSupply => Some(self.vcc(cx)? / 4.0),
            Input::HalfBattery => {
                let battery = self.wires.battery.expect("only a chip with VBAT has the channel");
                self.voltage(battery.net, cx).map(|volts| volts / 2.0)
            }
        };
        // The 8 bits of the ATtiny10's are the highest of the others'.
        let shift = if self.kind == Kind::Attiny10 { 2 } else { 0 };
        Ok(volts.map(|volts| code(volts, reference) >> shift))
    }

    /// End a conversion with `code`, requesting the interrupt from the edge
    /// `requested`. Returns whether another starts at once, in free running
    /// mode.
    fn complete(&mut self, code: Option<u16>, requested: u64) -> bool {
        if !self.locked {
            self.result = code;
        }
        self.adif = true;
        self.requested_from = requested;
        self.converting = self.free_running();
        self.converting
    }

    /// AVCC, which is on VCC's net, where a source holds it.
    fn vcc(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let rails = self.wires.rails;
        let volts = cx.nets.voltage(rails.vcc, rails.gnd);
        volts.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for AVCC" })
    }

    /// The voltage of AREF, if it is known.
    fn aref(&self, cx: &mut BusCx) -> Option<f64> {
        self.voltage(self.wires.aref, cx)
    }

    /// The voltage of the pin of a channel, if it is known.
    fn pin(&self, pin: usize, cx: &mut BusCx) -> Option<f64> {
        ulp_erratum::check(self.wires.inputs[pin], cx);
        self.voltage(self.wires.inputs[pin], cx)
    }

    /// The voltage of `net`, if it is known, and a finding if it is not.
    fn voltage(&self, net: NetId, cx: &mut BusCx) -> Option<f64> {
        let volts = cx.nets.voltage(net, self.wires.rails.gnd);
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// When the ADC or the comparator started the bandgap reference, if it is
    /// on for them: as the ADC was enabled or ACBG set (section 12.3.1).
    fn bandgap_since(&self, cx: &BusCx) -> Option<Time> {
        let enabled = self.enabled_at.map(|edge| cx.clock.time_of_edge(edge));
        let second = self.second.as_ref().and_then(|second| second.acbg_since);
        [enabled, self.comparator.acbg_since, second].into_iter().flatten().min()
    }

    /// Report a use of the bandgap reference by `by` before it has started,
    /// unless the brown-out detector keeps it on.
    fn bandgap_check(&self, by: &'static str, cx: &mut BusCx) {
        if let Some(bandgap) = self.references.bandgap {
            bandgap.check(self.bandgap_since(cx), by, cx);
        }
    }

    /// The result as ADCH and ADCL present it, as ADLAR has it.
    fn data(&self, cx: &mut BusCx) -> u16 {
        if self.result.is_none() {
            let by = "ADCL and ADCH after a conversion of an unknown voltage";
            cx.report(Finding::undefined_register(cx.time(), by));
        }
        let result = self.result.unwrap_or(0);
        if self.adlar() { result << 6 } else { result }
    }

    fn adcsra_read(&self, cycle: u64) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.aden, ADEN)
            | bit(self.busy() && cycle >= self.adsc_from, ADSC)
            | bit(self.adate, ADATE)
            | bit(self.adif, ADIF)
            | bit(self.adie, ADIE)
            | self.adps
    }

    fn adcsra_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (cycle, before) = (cx.cycle, (self.adate, self.selection()));
        let aden = value & ADEN != 0;
        if aden && self.busy() && value & ADPS != self.adps {
            return undefined("a change of ADPS during an ADC conversion");
        }
        if value & ADIF != 0 {
            self.adif = false;
        }
        if aden && !self.aden {
            (self.enabled_at, self.prescaler_from) = (Some(cycle), Some(cycle));
            (self.ckadc2_high, self.ckadc2_rose) = (true, false);
            self.initialised = false;
        }
        if !aden && self.aden {
            // Section 26.8.3: "Turning the ADC off while a conversion is in
            // progress, will terminate this conversion."
            (self.enabled_at, self.prescaler_from) = (None, None);
            self.requested = None;
            self.converting = false;
            self.disabled += 1;
        }
        self.aden = aden;
        self.adate = value & ADATE != 0;
        self.adie = value & ADIE != 0;
        self.adps = value & ADPS;
        self.internal_follow(cx);
        self.divider_follow(cx);
        if value & ADSC != 0 && aden && !self.busy() {
            self.request(cycle);
        }
        self.reselect(before, cx)
    }

    fn adcsrb_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (before, refs) = ((self.adate, self.selection()), self.refs());
        self.adcsrb = value & self.kind.adcsrb();
        self.multiplexer_follow(cx);
        self.refs_follow(refs, cx);
        self.reselect(before, cx)
    }

    /// The source of auto triggers that the ADC follows: ADTS, with ADATE
    /// set, but for free running mode.
    fn selection(&self) -> Option<u8> {
        (self.adate && self.adts() != 0).then_some(self.adts())
    }

    /// The net of the source that the ADC follows.
    fn trigger(&self) -> Option<NetId> {
        let source = usize::from(self.selection()?);
        self.wires.triggers.get(source - 1).copied()
    }

    /// Tell the sources which the ADC follows, now that it follows another
    /// than `before`, as ADATE and the selection were, and look at the new one
    /// a cycle later. The ATmega32U4's table 24-6 leaves out ADTS 12 to 15,
    /// which fault.
    fn reselect(
        &mut self,
        (adate, before): (bool, Option<u8>),
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let selection = self.selection();
        if selection == before {
            return Ok(());
        }
        if selection.is_some_and(|source| usize::from(source) > self.wires.triggers.len()) {
            return undefined("a reserved auto trigger source of the ADC (ADTS)");
        }
        for (source, drive) in [(before, Drive::Low), (selection, Drive::High)] {
            let select = source.and_then(|source| self.wires.selects[usize::from(source - 1)]);
            if let Some(driver) = select {
                cx.drive(driver, drive);
            }
        }
        // A switch with ADATE set before and after, in free running mode from
        // ADIF, which `trigger_high` has.
        self.settling = selection.map(|_| (cx.cycle + 1, adate && self.adate));
        if selection.is_none() {
            self.trigger_high = self.adif;
        }
        Ok(())
    }

    /// Ask for a conversion at the edge `at`, by other than a trigger.
    fn request(&mut self, at: u64) {
        self.adsc_from = at;
        self.requested = Some(Request { at, triggered: false });
    }

    /// Follow the source of auto triggers, and start a conversion at its
    /// rising edge (section 26.3).
    fn trigger_follow(&mut self, cx: &BusCx) {
        let Some(net) = self.trigger() else {
            self.trigger_high = self.adif;
            return;
        };
        let high = cx.nets.level(net) == Level::High;
        let edge = match self.settling {
            Some((at, _)) if cx.cycle < at => return,
            // A switch that came during a conversion is no edge after it.
            Some((at, from_another)) => from_another && cx.cycle == at,
            None => true,
        };
        self.settling = None;
        let was_high = std::mem::replace(&mut self.trigger_high, high);
        if edge && high && !was_high && self.aden && !self.busy() {
            let at = cx.cycle;
            self.prescaler_reset(at);
            self.adsc_from = self.edge_from(at) + ADSC_SET_AFTER;
            self.requested = Some(Request { at, triggered: true });
        }
    }
}

impl Compares for Regs {
    fn comparator(&mut self, index: usize) -> &mut Comparator {
        match &mut self.second {
            Some(second) if index == 1 => second,
            _ => &mut self.comparator,
        }
    }

    /// AIN0, and AIN1, or where there is none the bandgap reference, or with
    /// ACME set and ADEN clear a channel of the multiplexer (table 25-1,
    /// DS40002061B table 23-1, Atmel-7766J table 23-2).
    ///
    /// Atmel-7766J section 23.2 has "any of the ADC13..0 pins" for the
    /// ATmega32U4, but its table and the text after it have MUX2:0 alone select
    /// one, of ADC0 to ADC7. So with MUX5 set nobody knows which it is. Nor
    /// with MUX5:3 of the ATtiny84A not 0: DS40002269A table 15-1 has only
    /// MUX2:0 select one, and the text before it MUX1:0. On the ATtiny85 MUX1:0
    /// select one, whatever the others are (doc2586Q table 16-1), and the
    /// ATtiny13A has no others. On the ATtiny43U it is MUX1:0 by doc8048C
    /// section 15.1, and MUX2:0 up to 011 by its table 15-1.
    ///
    /// On the ATtiny261A ACM2:0 select the pins (doc8197C table 14-1). With
    /// both ACME and ADEN set, the table has only ACM 000, and section 14.1 has
    /// them select as without ACME.
    ///
    /// On the ATtiny441 each has its own pins, and what selects the multiplexer
    /// in ACSRnB: see [`Selection`]. The ATtiny828 is as the ATtiny441 without
    /// the second (doc8371A tables 47 and 48). On the ATtiny1634 it is as on
    /// the ATmega2560, with ACME in ACSRB and MUX3:0 (doc8303H table 18-1). For
    /// the ATtiny167 see `Regs::inputs_167`.
    fn inputs(&self, index: usize) -> Inputs {
        let ain = &self.wires.ain;
        if self.kind.has_admuxb() {
            let multiplexed = self.selections[index].is_multiplexed(index, self.aden);
            let negative =
                if multiplexed { self.multiplexed() } else { Negative::Net(ain[2 * index + 1]) };
            return Inputs { positive: ain[2 * index], negative };
        }
        if self.kind == Kind::Attiny167 {
            return self.inputs_167();
        }
        let (positive, negative) = self.acsrb.pins();
        if !self.acme() || self.aden {
            let negative = ain.get(negative).copied().map_or_else(|| self.bandgap(), Negative::Net);
            return Inputs { positive: ain[positive], negative };
        }
        let negative = match self.acsrb.positive() {
            Some(_) => self.multiplexed(),
            None => Negative::Unknown,
        };
        Inputs { positive: ain[positive], negative }
    }

    /// ADTS 1 has the first comparator's ACI trigger the ADC.
    fn triggers_adc(&self, index: usize) -> bool {
        index == 0 && self.aden && self.adate && self.adts() == 1
    }
}

impl Regs {
    /// The bandgap reference on the comparator's negative input.
    fn bandgap(&self) -> Negative {
        let bandgap = self.references.bandgap;
        bandgap.map_or(Negative::Unknown, |bandgap| Negative::Bandgap(bandgap.volts))
    }

    /// The inputs of the ATtiny87 and 167's comparator (DS40002167A tables 18-1
    /// and 18-2). With a channel that is not a pin, which "doesn't make sense",
    /// nothing is known of them, nor with ACIRS and another reference than that
    /// of 2.56 V.
    fn inputs_167(&self) -> Inputs {
        let (ain0, ain1) = (self.wires.ain[0], self.wires.ain[1]);
        let mut negative = Negative::Net(ain0);
        if self.comparator.acirs() {
            let part = 1 << ((self.adcsrb & ACIR_167) >> ACIR_167_SHIFT);
            let volts = self.references.internal[1].filter(|_| self.is_256());
            negative = volts
                .map_or(Negative::Unknown, |volts| Negative::Reference(volts / f64::from(part)));
        }
        if !self.acme() || self.aden {
            return Inputs { positive: ain1, negative };
        }
        match self.wires.inputs.get(usize::from(self.channel())) {
            Some(&positive) => Inputs { positive, negative },
            None => Inputs { positive: ain1, negative: Negative::Unknown },
        }
    }

    /// The negative input of the comparator that the ADC's multiplexer selects.
    fn multiplexed(&self) -> Negative {
        if self.multiplexer_off {
            return Negative::Unknown;
        }
        let mux5 = self.adcsrb & self.kind.mux5() != 0;
        let pin = usize::from(self.admux & 0b111);
        let pin = match self.kind {
            Kind::Atmega16u4 if mux5 => return Negative::Unknown,
            Kind::Attiny24 if self.admux & MUX5_0 > 0b111 => return Negative::Unknown,
            Kind::Attiny13 | Kind::Attiny25 => pin & 0b11,
            Kind::Attiny261 | Kind::Attiny828 => self.channel().into(),
            Kind::Attiny1634 | Kind::Attiny20 | Kind::Attiny40 => (self.admux & MUX3_0).into(),
            Kind::Attiny441 => self.admux.into(),
            _ => usize::from(mux5) << 3 | pin,
        };
        if self.kind.has_pin(pin) {
            Negative::Net(self.wires.inputs[pin])
        } else {
            Negative::Unknown
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(match self.layout.model(addr as u16) {
            ADCL => {
                // There is no ADCH to unlock it with on the ATtiny10.
                self.locked = self.kind != Kind::Attiny10;
                self.data(cx) as u8
            }
            ADCH => {
                self.locked = false;
                (self.data(cx) >> 8) as u8
            }
            ADCSRA => self.adcsra_read(cx.cycle),
            ADCSRB => {
                self.boost_check(cx)?;
                self.adcsrb
            }
            ADMUX => self.admux,
            ADMUXB => self.admuxb,
            AMISCR => self.amiscr,
            ACSR => self.comparator.read(self.inputs(0), self.bandgap_since(cx), cx),
            ACSRB if self.kind.has_admuxb() || self.kind.has_qtouch() => self.selections[0].read(),
            ACSRB if self.kind == Kind::Attiny102 => self.comparator.acsrb_read(),
            ACSRB => self.acsrb.read(),
            ACSR1A => {
                let (inputs, since) = (self.inputs(1), self.bandgap_since(cx));
                self.comparator(1).read(inputs, since, cx)
            }
            ACSR1B => self.selections[1].read(),
            DIDR0 => self.didr[0].read(),
            DIDR1 => self.didr[1].read(),
            DIDR2 => self.didr[2].read(),
            DIDR3 => self.didr[3].read(),
            addr => unreachable!("not an ADC register: {addr:#x}"),
        }))
    }

    /// ADCL and ADCH are read-only, so a write of them does nothing.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        match self.layout.model(addr as u16) {
            ADCSRA => self.adcsra_write(value, cx),
            ADCSRB if self.kind.has_qtouch() && value & QTOUCH_ADCSRB != 0 => {
                unmodelled("the hardware for capacitive touch sensing (ADCSRB VDEN, VDPD)")
            }
            ADCSRB if self.kind == Kind::Attiny43 && value & RESERVED_43 != 0 => {
                undefined("a one written to a reserved bit of ADCSRB")
            }
            ADMUX if self.kind.has_qtouch() && value & QTOUCH_ADMUX != 0 => {
                unmodelled("the hardware for capacitive touch sensing (ADMUX REFEN, ADC0EN)")
            }
            ADCSRB => self.adcsrb_write(value, cx),
            AMISCR if value & ISRCEN != 0 => unmodelled("the current source (AMISCR ISRCEN)"),
            AMISCR if value & XREFEN != 0 => {
                unmodelled("the ADC's internal reference on XREF (AMISCR XREFEN)")
            }
            AMISCR => {
                self.amiscr = value & AREFEN;
                self.aref_take(cx);
                Ok(())
            }
            address @ (ADMUX | ADMUXB) => {
                // The conversion keeps its channel to its end (doc8495H section
                // 16.6), and the document does not say what the comparator
                // gets.
                let changes = address == ADMUX || self.kind == Kind::Attiny828;
                let selects = self.kind.has_admuxb();
                if changes
                    && selects
                    && self.selections[0].is_multiplexed(0, self.aden)
                    && self.busy()
                {
                    return undefined(
                        "a change of the ADC's channel during a conversion with the multiplexer on \
                         the analog comparator (ACSR0B or ACSRB ACNMUX)",
                    );
                }
                if address == ADMUX {
                    self.admux_write(value, cx);
                } else {
                    self.admuxb_write(value, cx);
                }
                Ok(())
            }
            ACSR => {
                let written = self.comparator.write(value, cx);
                self.comparator.drive(cx);
                written
            }
            ACSRB if self.kind == Kind::Attiny828 => self.selections[0].single_write(value),
            ACSRB if self.kind.has_qtouch() => self.selections[0].acme_write(value),
            ACSRB if self.second.is_some() => self.selections[0].write(0, value),
            ACSRB if self.kind == Kind::Attiny102 => {
                self.comparator.acsrb_write(value);
                self.comparator.drive(cx);
                Ok(())
            }
            ACSRB => self.acsrb.write(value),
            ACSR1A => {
                let written = self.comparator(1).write(value, cx);
                self.comparator(1).drive(cx);
                written
            }
            ACSR1B => self.selections[1].write(1, value),
            DIDR0 => self.didr[0].write(value, cx),
            DIDR1 => self.didr[1].write(value, cx),
            DIDR2 => self.didr[2].write(value, cx),
            DIDR3 => self.didr[3].write(value, cx),
            ADCL | ADCH => Ok(()),
            addr => unreachable!("not an ADC register: {addr:#x}"),
        }
    }
}

impl Registers for Regs {
    /// The ADC's interrupt, while ADIF and ADIE are set, and the
    /// comparator's, while ACI and ACIE are.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.adif && self.adie && cycle >= self.requested_from;
        let second = self.second.as_ref().map_or(0, Comparator::interrupts);
        u64::from(requested) << self.vector | self.comparator.interrupts() | second
    }

    /// Entering the handler clears ADIF, or ACI (section 25.2.2).
    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if vector == self.vector {
            self.adif = false;
            return true;
        }
        let ours = self.comparator.acknowledge(vector);
        self.comparator.drive(cx);
        ours || self.second.as_mut().is_some_and(|second| second.acknowledge(vector))
    }

    /// The noise canceler starts a conversion in ADC noise reduction and
    /// idle mode. The other modes stop the chip's clock, and with it a
    /// conversion.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let Some(mode) = mode.and_then(Mode::of) else {
            return Ok(false);
        };
        if mode.stops_main_clock() {
            if self.busy() {
                return unmodelled("a sleep mode that stops the ADC's clock during a conversion");
            }
            // INT0 and pin changes are detected in those modes too.
            if self.aden && self.selection() == Some(BY_INT0) {
                return undefined(
                    "a sleep mode that stops the ADC's clock with INT0 triggering it (ADTS)",
                );
            }
            let has_pcint = matches!(
                self.kind,
                Kind::Attiny13 | Kind::Attiny25 | Kind::Attiny10 | Kind::Attiny102
            );
            let by_pcint = has_pcint && self.selection() == Some(BY_PCINT_25);
            if self.aden && by_pcint {
                return undefined(
                    "a sleep mode that stops the ADC's clock with a pin change interrupt \
                     triggering it (ADTS)",
                );
            }
            let has_watchdog = matches!(self.kind, Kind::Attiny261 | Kind::Attiny167);
            let by_watchdog = has_watchdog && self.selection() == Some(BY_WDT_261);
            if self.aden && by_watchdog {
                return undefined(
                    "a sleep mode that stops the ADC's clock with the watchdog triggering it (ADTS)",
                );
            }
            return Ok(false);
        }
        if !self.aden {
            return Ok(false);
        }
        if self.busy() || self.adate {
            return undefined(if mode == Mode::Idle {
                "idle mode with the ADC busy or auto triggered"
            } else {
                "ADC noise reduction mode with the ADC busy or auto triggered"
            });
        }
        self.request(cx.cycle);
        Ok(true)
    }

    /// PRADC. DS40002061B section 10.11.3: "The ADC must be disabled before
    /// shut down. The analog comparator cannot use the ADC input MUX when the
    /// ADC is shut down." Disabled, the ADC does nothing with its clock, and
    /// the comparator has clkI/O's.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal != power::STOP {
            Ok(())
        } else if self.aden {
            undefined("shutting the ADC down while it is enabled (PRADC, ADCSRA ADEN)")
        } else if self.acme() {
            undefined("shutting the ADC down with its multiplexer on the comparator (ACME, ACNMUX)")
        } else {
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests;
