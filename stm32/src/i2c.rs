//! I2C, the I²C interface of the STM32C0, G0, F3 and U5, as a controller and
//! as a target.
//!
//! RM0490 rev 6 chapter 25, RM0444 rev 6 chapter 32 and RM0316 rev 10 chapter
//! 28 describe it, and RM0456 rev 7 chapter 65. The sections cited are
//! RM0490's. The F3's differences are at [`f3_add`], and the U5's at
//! [`u5_add`].
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function generates the bus's START and
//! STOP conditions, the address and the bytes on the signals `<name>_SCL`
//! and `<name>_SDA`, which the GPIO ports route to pins in open-drain
//! alternate-function mode. It reads the lines back through
//! `<name>_SCL_IN` and `<name>_SDA_IN` (see [`crate::input_signal`]). A
//! released line is high on the signal, which a pin in open-drain mode
//! turns into the pull-up's level, and a pin in push-pull mode would
//! drive high.
//!
//! Timing (section 25.4.9), in periods of I2CCLK, which is PCLK or SYSCLK, or
//! the HSI on the F3: the
//! controller detects its own edges of SCL `tSYNC` after them, and counts
//! SCL low for tSCLL = (SCLL + 1) × tPRESC and high for tSCLH = (SCLH + 1)
//! × tPRESC from there, with tPRESC = (PRESC + 1) × tI2CCLK. A target that
//! holds SCL low stretches the low period. After SCL falls, SDA changes
//! after tSDADEL = SDADEL × tPRESC + tI2CCLK (section 25.4.5), and SCL is
//! held low for tSCLDEL = (SCLDEL + 1) × tPRESC after that at least.
//! SCLH also gives the hold time of a START and the set-up time of a STOP,
//! and SCLL the set-up time of a repeated START and the bus free time
//! before a START. The controller reads SDA when it detects SCL high.
//! SDA set up for less than one I2CCLK period before SCL rises is a finding:
//! the chip reads the bit before it then (ES0418 rev 6 section 2.11.1, ES0568
//! rev 4 section 2.8.1).
//!
//! On SYSCLK, the I2C counts in a clock domain that runs at SYSCLK, one cycle
//! an I2CCLK period (see [`crate::gate`]). It takes its I2CCLK as PE is set,
//! and RCC refuses a change of it while the I2C is clocked.
// TODO: measure on hardware: tSYNC, which section 25.4.9 gives as two to
// three I2CCLK periods plus the delays of the noise filters (the model: three
// periods and DNF, without the analog filter's delay); when the controller
// reads SDA in the high period (the model: as it detects SCL high); and the
// bus free time and repeated START set-up time that SCLL gives (the model:
// tSCLL from SDA rising, and from SCL detected high).
//!
//! Transfers (sections 25.4.7 and 25.4.9): setting START sends a START, or a
//! repeated START after TC, and the 7-bit address from SADD with RD_WRN.
//! NBYTES bytes follow. A controller transmitter takes each byte from
//! I2C_TXDR after the ninth clock of the last, and sets TXIS while I2C_TXDR
//! is empty and a byte of the NBYTES is still to come. Until it has the
//! byte it holds SCL low. A controller receiver puts each byte in
//! I2C_RXDR after its eighth clock, holding SCL low before the ninth while
//! RXNE is still set, and answers the last byte of the transfer with a
//! NACK. With RELOAD, the end of the NBYTES sets TCR and holds SCL low
//! until NBYTES is written. Otherwise AUTOEND sends a STOP, or TC is set
//! and SCL held low until START or STOP is set. A NACK from the target
//! sets NACKF and sends a STOP. A STOP the controller sends sets STOPF.
//! BUSY is set from the START to the STOP. Clearing PE releases the lines
//! and clears the flags (section 25.4.6).
// TODO: check on hardware whether a controller receiver with RELOAD answers
// the last byte of the NBYTES with an ACK and sets TCR after its ninth clock,
// as the model does, and what PE kept low for fewer than three APB cycles
// does.
//!
//! The interrupt is RXNE & RXIE, TXIS & TXIE, STOPF & STOPIE, TC or TCR
//! with TCIE, and NACKF & NACKIE, from the edge after the flag rises.
//!
//! DMA (section 25.7): TXIS with TXDMAEN requests a write of I2C_TXDR on the
//! signal `<name>_TX_DMA`, and RXNE with RXDMAEN a read of I2C_RXDR on
//! `<name>_RX_DMA`, which the DMAMUX routes to the DMA (see
//! [`crate::dmamux`]). Software still sets up each transfer and sets START.
//!
//! The registers take words (section 25.9), and a byte or half-word access is
//! the word that the APB bridge makes of it (see [`crate::apb`]).
//!
//! RCC may stop the I2C's clock. During a transfer the controller stands still
//! until the clock is back, which is a finding, and then goes on where it was.
//! A line that it holds low stays low. With an APB prescaler above 1 that is a
//! fault, as PCLK need not have an edge where the controller goes on.
//!
//! With an own address or the general call on, a START from another
//! controller makes the I2C follow the bus as a target, which `target`
//! describes. Setting START or STOP is a fault then. A controller does not
//! answer to its own address: in ST's I2C_TwoBoards_AdvComIT for the
//! NUCLEO-C031C6 both boards have the address that the one sends to.
//!
//! Not modelled, and a fault: target byte control and NOSTRETCH, 10-bit
//! addressing, SMBus (PEC, alerts,
//! timeouts, the host and device addresses), wake-up from Stop but on the U5,
//! an I2CCLK other than PCLK, SYSCLK or the F3's HSI, which RCC refuses,
//! configuration that sections 25.4.5 and 25.9 rule out while PE is set,
//! I2C_TIMINGR that breaks the clock requirements of section 25.4.3, and
//! setting STOP outside a transfer. So is Stop mode with PE set and WUPEN
//! clear: "the I2C peripheral must be disabled before entering Stop mode"
//! (section 25.4.16). On the bus: another device that pulls SCL low in the high
//! period, or SDA low while the controller sends a 1, which means arbitration
//! with another controller, and a START or STOP from another device.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::apb::Word;
use crate::clocks::{Apb, apb_of};
use crate::dmamux::{Requests, request_of};
use crate::gate::{self, Gate, Hold, InStop, is_unclocked};
use crate::rtc::{ALARM_TRIGGERS, WAKE_UP};
use crate::trigger::{COMP1, COMP2, Input, Triggers};
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, input_signal,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

#[cfg(feature = "stm32f4")]
pub mod f4;
mod target;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const OAR1: u32 = 0x08;
    pub const OAR2: u32 = 0x0C;
    pub const TIMINGR: u32 = 0x10;
    pub const TIMEOUTR: u32 = 0x14;
    pub const ISR: u32 = 0x18;
    pub const ICR: u32 = 0x1C;
    pub const PECR: u32 = 0x20;
    pub const RXDR: u32 = 0x24;
    pub const TXDR: u32 = 0x28;
    /// On the STM32U5 only.
    pub const AUTOCR: u32 = 0x2C;
}

// I2C_CR1, section 25.9.1.
pub const PE: u32 = 1 << 0;
pub const TXIE: u32 = 1 << 1;
pub const RXIE: u32 = 1 << 2;
pub const ADDRIE: u32 = 1 << 3;
pub const NACKIE: u32 = 1 << 4;
pub const STOPIE: u32 = 1 << 5;
pub const TCIE: u32 = 1 << 6;
pub const ERRIE: u32 = 1 << 7;
pub const DNF: u32 = 0xF << 8;
pub const ANFOFF: u32 = 1 << 12;
pub const TXDMAEN: u32 = 1 << 14;
pub const RXDMAEN: u32 = 1 << 15;
pub const SBC: u32 = 1 << 16;
pub const NOSTRETCH: u32 = 1 << 17;
pub const WUPEN: u32 = 1 << 18;
pub const GCEN: u32 = 1 << 19;
pub const SMBHEN: u32 = 1 << 20;
pub const SMBDEN: u32 = 1 << 21;
pub const ALERTEN: u32 = 1 << 22;
pub const PECEN: u32 = 1 << 23;
// On the STM32U5 only: RM0456 rev 7 section 65.9.1.
pub const FMP: u32 = 1 << 24;
pub const ADDRACLR: u32 = 1 << 30;
pub const STOPFACLR: u32 = 1 << 31;

// I2C_CR2, section 25.9.2.
pub const SADD: u32 = 0x3FF;
pub const RD_WRN: u32 = 1 << 10;
pub const ADD10: u32 = 1 << 11;
pub const HEAD10R: u32 = 1 << 12;
pub const START: u32 = 1 << 13;
pub const STOP: u32 = 1 << 14;
pub const NACK: u32 = 1 << 15;
pub const NBYTES: u32 = 0xFF << 16;
pub const RELOAD: u32 = 1 << 24;
pub const AUTOEND: u32 = 1 << 25;
pub const PECBYTE: u32 = 1 << 26;

// I2C_ISR, section 25.9.7.
pub const TXE: u32 = 1 << 0;
pub const TXIS: u32 = 1 << 1;
pub const RXNE: u32 = 1 << 2;
pub const ADDR: u32 = 1 << 3;
pub const NACKF: u32 = 1 << 4;
pub const STOPF: u32 = 1 << 5;
pub const TC: u32 = 1 << 6;
pub const TCR: u32 = 1 << 7;
pub const BUSY: u32 = 1 << 15;
pub const DIR: u32 = 1 << 16;
pub const ADDCODE: u32 = 0x7F << 17;

// I2C_ICR, section 25.9.8.
pub const ADDRCF: u32 = 1 << 3;
pub const NACKCF: u32 = 1 << 4;
pub const STOPCF: u32 = 1 << 5;
pub const BERRCF: u32 = 1 << 8;
pub const ARLOCF: u32 = 1 << 9;
pub const OVRCF: u32 = 1 << 10;
pub const PECCF: u32 = 1 << 11;
pub const TIMOUTCF: u32 = 1 << 12;
pub const ALERTCF: u32 = 1 << 13;

// I2C_AUTOCR, RM0456 rev 7 section 65.9.12.
pub const TCDMAEN: u32 = 1 << 6;
pub const TCRDMAEN: u32 = 1 << 7;
pub const TRIGSEL: u32 = 0xF << 16;
pub const TRIGPOL: u32 = 1 << 20;
pub const TRIGEN: u32 = 1 << 21;

/// OA1EN in I2C_OAR1 and OA2EN in I2C_OAR2 (sections 25.9.3 and 25.9.4).
const OA_EN: u32 = 1 << 15;
/// OA1MODE in I2C_OAR1: a 10-bit address (section 25.9.3).
const OA1MODE: u32 = 1 << 10;
/// TIMOUTEN and TEXTEN in I2C_TIMEOUTR (section 25.9.6).
const TIMEOUT_EN: u32 = 1 << 15 | 1 << 31;
// The reserved bits of the registers that have them, sections 25.9.1,
// 25.9.2 to 25.9.5, 25.9.8 and 25.9.11.
const CR1_RESERVED: u32 = 0xFF00_2000;
const U5_CR1_RESERVED: u32 = CR1_RESERVED & !(FMP | ADDRACLR | STOPFACLR);
const CR2_RESERVED: u32 = 0xF800_0000;
const OAR1_RESERVED: u32 = !(OA_EN | OA1MODE | 0x3FF);
const OAR2_RESERVED: u32 = !(OA_EN | 0x7FE);
const TIMINGR_RESERVED: u32 = 0xF << 24;
const ICR_RESERVED: u32 =
    !(ADDRCF | NACKCF | STOPCF | BERRCF | ARLOCF | OVRCF | PECCF | TIMOUTCF | ALERTCF);
const TXDR_RESERVED: u32 = !0xFF;
const AUTOCR_RESERVED: u32 = !(TCDMAEN | TCRDMAEN | TRIGSEL | TRIGPOL | TRIGEN);

/// The bits of I2C_CR1 whose features the model refuses, with what they
/// are.
const CR1_REFUSED: &[(u32, &str)] = &[
    (SBC | NOSTRETCH, "I2C target byte control and NOSTRETCH (SBC, NOSTRETCH)"),
    (SMBHEN | SMBDEN | ALERTEN | PECEN, "SMBus (SMBHEN, SMBDEN, ALERTEN, PECEN)"),
];

/// The registers of I2C1, with the reset values of section 25.9.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OAR1", offset: reg::OAR1, reset: Some(0) },
    ModelledRegister { name: "OAR2", offset: reg::OAR2, reset: Some(0) },
    ModelledRegister { name: "TIMINGR", offset: reg::TIMINGR, reset: Some(0) },
    ModelledRegister { name: "TIMEOUTR", offset: reg::TIMEOUTR, reset: Some(0) },
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(TXE) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "PECR", offset: reg::PECR, reset: Some(0) },
    ModelledRegister { name: "RXDR", offset: reg::RXDR, reset: Some(0) },
    ModelledRegister { name: "TXDR", offset: reg::TXDR, reset: Some(0) },
];

/// The register that only the STM32U5 has, with its reset value.
pub const U5_REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "AUTOCR", offset: reg::AUTOCR, reset: Some(0) }];

/// A line of the bus: the controller's driver on its signal, and the
/// signal that reads the pin back.
#[derive(Clone, Copy)]
struct Line {
    driver: DriverId,
    input: NetId,
}

/// Add an I2C interface of the STM32C0 or G0, with its SCL and SDA signals.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("I2C1 has one interrupt") };
    let regs = variant_add(description, irq, Variant::C0G0, cx);
    regs_add(description, regs, cx);
}

/// Add an I2C interface of the STM32F3.
///
/// RM0316 rev 10 chapter 28 has the C0's I2C, with two vectors. I2C_EV has
/// the flags that the model raises, and I2C_ER the errors, which it does not
/// (table 158). I2CCLK is the HSI, as RCC_CFGR3's I2CxSW is after reset
/// (section 9.4.13), and RCC refuses SYSCLK. The model counts its periods in
/// HCLK cycles, so with PE set HCLK has to be a multiple of 8 MHz and stay
/// as it is, and the HSI on. ES0261 rev 5 section 2.6.6 has BERR rise
/// spuriously in a controller's transfers, which the model cannot say when,
/// so a START with ERRIE set is a finding.
pub fn f3_add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[ev, _er] = description.interrupts.as_slice() else {
        panic!("an I2C of the STM32F3 has two interrupts")
    };
    let regs = variant_add(description, ev, Variant::F3, cx);
    regs_add(description, regs, cx);
}

/// Add an I2C interface of the STM32U5.
///
/// RM0456 rev 7 chapter 65 has the C0's I2C, with two vectors as on the F3
/// (table 186). I2CCLK is the clock that RCC_CCIPR1 and RCC_CCIPR3 select, the
/// PCLK of its APB after reset. ES0587 rev 6 section 2.15.2 has the spurious
/// BERR of the F3, and section 2.15.1 the set-up time of SDA of the C0.
///
/// I2C_AUTOCR is new. With TRIGEN an edge of the trigger that TRIGSEL selects
/// sets START (section 65.4.16). One during a transfer is a fault, as no
/// document says what it does, and so is RCC closing the gate while a trigger
/// is awaited. TC with TCDMAEN and TCR with
/// TCRDMAEN request a write of I2C_CR2 on the signal `<name>_EVC_DMA` (section
/// 65.7.3). START and STOP together, once TC is set, send a STOP and then a
/// START.
///
/// With WUPEN the I2C works in Stop mode (section 65.4.16). A START of another
/// controller has it ask for its kernel clock, until the STOP if it is
/// addressed and until the end of the address if not. Its own transfer has it
/// ask from START to STOP. A target holds SCL low while the clock starts.
// Section 65.4.16 does not say so. RM0444 rev 6 section 32.4.16 does: the I2C
// "starts the HSI16 oscillator and stretches SCL low until the oscillator wakes
// up". TODO: check on hardware.
///
/// FMP in I2C_CR1 has the pins drive with their Fast-mode Plus output (see
/// [`crate::strength`]), and ADDRACLR and STOPFACLR keep ADDR and STOPF clear.
// TODO: measure how long a write of I2C_CR1, I2C_CR2 or an own address waits
// for the one before. Section 65.9.1 has "up to 2 x i2c_pclk + 6 x i2c_ker_ck",
// and the model no wait.
pub fn u5_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[ev, _er] = description.interrupts.as_slice() else {
        panic!("an I2C of the STM32U5 has two interrupts")
    };
    let apb = apb_of(chip, &description.name).expect("an I2C is on an APB");
    let regs = variant_add(description, ev, Variant::U5(apb), cx);
    let name = &description.name;
    let inputs = if name == "I2C3" { I2C3_TRIGGERS } else { TRIGGERS };
    let signals = [request_of(name, "EVC"), format!("{name}_FMP")];
    let regs = Regs {
        autonomous: Some(Autonomous {
            triggers: Triggers::new(description.base, "an I2C's trigger", inputs, cx),
            drivers: signals.map(|signal| {
                let net = cx.signal(&signal);
                (cx.sim.driver_add(net, INTERNAL), None)
            }),
        }),
        ..regs
    };
    regs_add(description, regs, cx);
}

/// The triggers of I2C1, I2C2 and I2C4 that have a model, by TRIGSEL: RM0456
/// rev 7 table 657.
const TRIGGERS: &[(u32, Input)] = &[
    (0, Input::Signal("GPDMA1_CH0_TC")),
    (1, Input::Signal("GPDMA1_CH1_TC")),
    (2, Input::Signal("GPDMA1_CH2_TC")),
    (3, Input::Signal("GPDMA1_CH3_TC")),
    (4, Input::Exti(5)),
    (5, Input::Exti(9)),
    (6, Input::Signal("LPTIM1_CH1")),
    (7, Input::Signal("LPTIM2_CH1")),
    (8, Input::Signal(COMP1)),
    (9, Input::Signal(COMP2)),
    (10, Input::Signal(ALARM_TRIGGERS[0])),
    (11, Input::Signal(WAKE_UP)),
];

/// Those of I2C3: table 658.
const I2C3_TRIGGERS: &[(u32, Input)] = &[
    (0, Input::Signal("LPDMA1_CH0_TC")),
    (1, Input::Signal("LPDMA1_CH1_TC")),
    (2, Input::Signal("LPDMA1_CH2_TC")),
    (3, Input::Signal("LPDMA1_CH3_TC")),
    (4, Input::Exti(5)),
    (5, Input::Exti(8)),
    (6, Input::Signal("LPTIM1_CH1")),
    (7, Input::Signal("LPTIM3_CH1")),
    (8, Input::Signal(COMP1)),
    (9, Input::Signal(COMP2)),
    (10, Input::Signal(ALARM_TRIGGERS[0])),
    (11, Input::Signal(WAKE_UP)),
];

/// What only the STM32U5's I2Cs have.
#[derive(Clone)]
struct Autonomous {
    triggers: Triggers,
    /// The drivers of the DMA request for control events and of the signal of
    /// FMP, and what each last drove.
    drivers: [(DriverId, Option<bool>); 2],
}

impl Autonomous {
    fn drive(&mut self, levels: [bool; 2], cx: &mut BusCx) {
        for ((driver, driven), level) in self.drivers.iter_mut().zip(levels) {
            if driven.replace(level) != Some(level) {
                cx.drive(*driver, if level { Drive::High } else { Drive::Low });
            }
        }
    }
}

/// The I2Cs that share this model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Variant {
    /// The STM32C0's and G0's, on PCLK.
    C0G0,
    /// The STM32F3's, on the HSI.
    F3,
    /// The STM32U5's, on the PCLK of this APB.
    U5(Apb),
}

impl Variant {
    /// Why ERRIE is a finding in a controller's transfer, if it is.
    fn spurious_bus_error(self) -> Option<&'static str> {
        match self {
            Variant::C0G0 => None,
            Variant::F3 => Some(
                "BERR may rise spuriously in a controller's transfer, and with ERRIE request the \
                 error interrupt (ES0261 rev 5 section 2.6.6)",
            ),
            Variant::U5(_) => Some(
                "BERR may rise spuriously in a controller's transfer, and with ERRIE request the \
                 error interrupt (ES0587 rev 6 section 2.15.2)",
            ),
        }
    }
}

/// The HSI's frequency, which clocks the STM32F3's I2C: RM0316 rev 10 section
/// 9.2.2.
const HSI_HZ: u64 = 8_000_000;

/// The registers of an I2C, with its signals.
fn variant_add(
    description: &PeripheralDescription,
    irq: u32,
    variant: Variant,
    cx: &mut Context,
) -> Regs {
    let name = &description.name;
    let mut line = |signal: &str| {
        let signal = format!("{name}_{signal}");
        let output = cx.signal(&signal);
        Line {
            driver: cx.sim.driver_add(output, INTERNAL),
            input: cx.signal(&input_signal(&signal)),
        }
    };
    let (scl, sda) = (line("SCL"), line("SDA"));
    let requests = Requests::add(name, cx);
    let mut regs = Regs::new(description, cx.gate(name), irq, scl, sda, requests);
    regs.variant = variant;
    regs
}

fn regs_add(description: &PeripheralDescription, regs: Regs, cx: &mut Context) {
    let last = description.base + description.size - 1;
    let name = &description.name;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Wait for START with PE set, or for the trigger that sets it, and run the
/// transfers that follow, until a STOP or until PE is cleared.
async fn behaviour(cx: Cx<Regs>) {
    let (scl, sda) = cx.regs(|regs| (regs.scl.input, regs.sda.input));
    loop {
        let mut before = cx.level(sda);
        while !cx.regs(|regs| regs.cr1 & PE != 0 && regs.cr2 & START != 0) {
            let (listens, trigger) = cx.regs(|regs| (regs.listens(), regs.trigger()));
            let nets = listens.then_some(sda).into_iter().chain(trigger);
            // The edge at which the interrupt is requested, in Stop mode.
            let is_due = cx.regs(|regs| regs.is_due(cx.now()));
            let due = is_due.then(|| cx.until(cx.now() + 1));
            first(nets.map(|net| cx.changed(net)).chain([cx.written()]).chain(due)).await;
            cx.access(|regs, bus| regs.trigger_take(false, bus));
            let after = cx.level(sda);
            let start = before == Level::High && after == Level::Low;
            if start && cx.level(scl) == Level::High && cx.regs(|regs| regs.listens()) {
                // A fault stops the target, and clearing PE releases the lines.
                if let Err(Stopped::Faulted) = target::Target::new(&cx).run().await {
                    std::future::pending::<()>().await;
                }
                cx.access(|regs, bus| regs.trigger_take(true, bus));
                before = cx.level(sda);
                continue;
            }
            before = after;
        }
        if cx.access(|_, bus| is_unclocked(bus)) {
            // The clock starts, as it was asked for in Stop mode.
            cx.clocks(1).await;
        }
        let errors_on = cx.regs(|regs| (regs.cr1 & ERRIE != 0).then_some(regs.variant));
        if let Some(by) = errors_on.and_then(Variant::spurious_bus_error) {
            let time = cx.nets(|_, clock| clock.time_of_edge(cx.now()));
            cx.report(Finding::erratum(time, by));
        }
        let mut controller = Controller::new(&cx);
        // Clearing PE released the lines. A fault stops the machine.
        if let Err(Stopped::Faulted) = controller.run().await {
            std::future::pending::<()>().await;
        }
        cx.access(|regs, bus| regs.trigger_take(true, bus));
    }
}

/// Why the controller stopped short.
enum Stopped {
    /// PE was cleared, or START before it was sent.
    Disabled,
    /// Something the model does not cover, now a fault.
    Faulted,
}

/// What the controller does after the NBYTES of a transfer.
enum Next {
    Stop,
    RepeatedStart,
}

/// The controller during one run from START to STOP, with I2C_TIMINGR's
/// delays in cycles of HCLK.
struct Controller<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the run began.
    enabled: u64,
    scl: Line,
    sda: Line,
    /// tI2CCLK.
    i2cclk: u64,
    /// tSYNC, from an edge of SCL to its detection.
    sync: u64,
    scll: u64,
    sclh: u64,
    sdadel: u64,
    scldel: u64,
    /// When the controller last detected SCL low, while it holds it low.
    low_at: u64,
}

impl<'a> Controller<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        let (regs_timing, enabled, scl, sda, i2cclk, dnf) = cx.regs(|regs| {
            (regs.timingr, regs.enabled, regs.scl, regs.sda, regs.i2cclk, (regs.cr1 & DNF) >> 8)
        });
        let field = |shift: u32, mask: u32| u64::from(regs_timing >> shift & mask);
        let presc = (field(28, 0xF) + 1) * i2cclk;
        Controller {
            cx,
            enabled,
            scl,
            sda,
            i2cclk,
            sync: (3 + u64::from(dnf)) * i2cclk,
            scll: (field(0, 0xFF) + 1) * presc,
            sclh: (field(8, 0xFF) + 1) * presc,
            sdadel: field(16, 0xF) * presc + i2cclk,
            scldel: (field(20, 0xF) + 1) * presc,
            low_at: 0,
        }
    }

    /// Whether PE is still set, as when the run began.
    fn check(&self) -> Result<(), Stopped> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) {
            Ok(())
        } else {
            Err(Stopped::Disabled)
        }
    }

    fn fault(&self, what: &'static str) -> Stopped {
        self.cx.fault(PeripheralFault::Unmodelled { what });
        Stopped::Faulted
    }

    /// Wait until `cycle`.
    async fn until(&self, cycle: u64) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            first([self.cx.until(cycle), self.cx.written()]).await;
        }
    }

    /// Wait until the registers say `done`, holding SCL low meanwhile.
    async fn stretch(&self, done: impl Fn(&Regs) -> bool) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.regs(|regs| done(regs)) {
                return Ok(());
            }
            self.cx.written().await;
        }
    }

    /// Drive a line low, or release it high.
    fn drive(&self, line: Line, high: bool) {
        self.cx.drive(line.driver, if high { Drive::High } else { Drive::Low });
    }

    /// The level of a line now, as a bit. A floating line, as without a
    /// pull-up, or one at a level nobody knows is a finding, and stops the
    /// controller.
    fn level(&self, line: Line) -> Result<bool, Stopped> {
        let (level, time) =
            self.cx.nets(|nets, clock| (nets.level(line.input), clock.time_of_edge(self.cx.now())));
        match Finding::unclear_input(level, line.input, time, "an I2C controller") {
            Some(finding) => {
                self.cx.report(finding);
                Err(Stopped::Faulted)
            }
            None => Ok(level == Level::High),
        }
    }

    /// Pull SCL low, and note when the controller detects it.
    fn scl_low(&mut self) {
        self.drive(self.scl, false);
        self.low_at = self.cx.now() + self.sync;
    }

    /// Release SCL at the end of the low period, and tSCLDEL after SDA
    /// changed at `sda_at`, wait for it to rise, as a target may hold it
    /// low, and return when the controller detects it high.
    async fn scl_high(&self, sda_at: u64) -> Result<u64, Stopped> {
        let release = (self.low_at + self.scll).max(sda_at + self.scldel);
        self.until(release).await?;
        self.drive(self.scl, true);
        // What the line reads now is from before the release reached it.
        first([self.cx.changed(self.scl.input), self.cx.written()]).await;
        while !self.level(self.scl)? {
            self.check()?;
            first([self.cx.changed(self.scl.input), self.cx.written()]).await;
        }
        let high_at = self.cx.now() + self.sync;
        self.until(high_at).await?;
        Ok(high_at)
    }

    /// Keep SCL high until `until`, with SDA at `sda` once a change the
    /// controller made to it has come through, watching that nobody else
    /// pulls SCL low or changes SDA, which would be another controller or a
    /// misplaced START or STOP.
    async fn hold_high(&self, until: u64, sda: bool) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.now() >= until {
                return Ok(());
            }
            let changes = [self.cx.changed(self.scl.input), self.cx.changed(self.sda.input)];
            first(changes.into_iter().chain([self.cx.until(until), self.cx.written()])).await;
            if !self.level(self.scl)? {
                return Err(self.fault(
                    "another device pulling SCL low in its high period, which only another \
                     I2C controller does",
                ));
            }
            if self.level(self.sda)? != sda {
                return Err(self.fault(
                    "another device changing SDA while SCL is high: a START or STOP, or \
                     arbitration with another I2C controller",
                ));
            }
        }
    }

    /// One clock with SDA at `bit` from tSDADEL after SCL fell, ending with
    /// SCL low again. Returns SDA as the controller read it.
    async fn clock(&mut self, bit: bool) -> Result<bool, Stopped> {
        self.until(self.low_at + self.sdadel).await?;
        self.drive(self.sda, bit);
        let high_at = self.scl_high(self.cx.now()).await?;
        self.set_up_check()?;
        let read = self.level(self.sda)?;
        self.hold_high(high_at + self.sclh, read).await?;
        self.scl_low();
        Ok(read)
    }

    /// Whether SDA was set up for one I2CCLK period at least when SCL rose.
    /// A change of SDA after that, up to now, as the controller reads it, is
    /// a finding, and stops the controller.
    ///
    /// ES0418 rev 6 section 2.11.1 and ES0568 rev 4 section 2.8.1: with a
    /// setup time shorter than one I2CCLK period, the chip reads the bit
    /// before the one on SDA.
    fn set_up_check(&self) -> Result<(), Stopped> {
        let late = self.cx.nets(|nets, clock| {
            let now = self.cx.now();
            let at = clock.time_of_edge(now);
            // Not from edge to edge, between which the clock may have stopped.
            let period = (at - clock.cycle_start(now)) * self.i2cclk;
            let rose = nets.stretch_at(self.scl.input, at).0;
            let changed = nets.stretch_at(self.sda.input, at).0;
            (changed + period > rose).then_some(rose)
        });
        match late {
            Some(rose) => {
                self.cx.report(Finding::setup_time(self.sda.input, rose, "an I2C controller"));
                Err(Stopped::Faulted)
            }
            None => Ok(()),
        }
    }

    /// Send a byte. Returns whether the target acknowledged it.
    async fn send(&mut self, byte: u8) -> Result<bool, Stopped> {
        for index in (0..8).rev() {
            let bit = byte >> index & 1 != 0;
            let read = self.clock(bit).await?;
            if bit && !read {
                return Err(self.fault(
                    "another device pulling SDA low while the I2C controller sends a 1, which \
                     is arbitration with another controller",
                ));
            }
        }
        Ok(!self.clock(true).await?)
    }

    /// Receive the eight bits of a byte.
    async fn receive(&mut self) -> Result<u8, Stopped> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.clock(true).await?);
        }
        Ok(byte)
    }

    /// Change the registers at the cycle being processed, keeping the
    /// interrupt request from before for it, and drive the DMA requests that
    /// the change sets or clears.
    fn change<T>(&self, change: impl FnOnce(&mut Regs, u64) -> T) -> T {
        self.cx.access(|regs, bus| {
            let cycle = bus.cycle;
            let result = regs.noting(cycle, |regs| change(regs, cycle));
            regs.drive_requests(bus);
            result
        })
    }

    /// A START from an idle bus, after the bus free time.
    async fn start(&mut self) -> Result<(), Stopped> {
        let free = self.cx.regs(|regs| regs.free_at) + self.scll;
        self.until(free).await?;
        if self.cx.regs(|regs| regs.cr2 & START == 0) {
            return Err(Stopped::Disabled);
        }
        if !self.level(self.scl)? || !self.level(self.sda)? {
            return Err(self.fault("a START while another device holds the I2C bus"));
        }
        self.drive(self.sda, false);
        self.change(|regs, _| regs.busy = true);
        let start = self.cx.now();
        self.hold_high(start + self.sclh, false).await?;
        self.scl_low();
        Ok(())
    }

    /// A repeated START, from SCL low after the ninth clock.
    async fn repeated_start(&mut self) -> Result<(), Stopped> {
        self.until(self.low_at + self.sdadel).await?;
        self.drive(self.sda, true);
        let high_at = self.scl_high(self.cx.now()).await?;
        self.hold_high(high_at + self.scll, true).await?;
        self.drive(self.sda, false);
        let start = self.cx.now();
        self.hold_high(start + self.sclh, false).await?;
        self.scl_low();
        Ok(())
    }

    /// A STOP, from SCL low after the ninth clock. Sets STOPF.
    async fn stop(&mut self) -> Result<(), Stopped> {
        self.until(self.low_at + self.sdadel).await?;
        self.drive(self.sda, false);
        let high_at = self.scl_high(self.cx.now()).await?;
        self.hold_high(high_at + self.sclh, false).await?;
        self.drive(self.sda, true);
        self.change(|regs, cycle| {
            regs.stopf = regs.cr1 & STOPFACLR == 0;
            regs.busy = false;
            regs.cr2 &= !(STOP | NACK);
            regs.writing = false;
            regs.free_at = cycle;
        });
        Ok(())
    }

    /// From START to STOP: the transfers that START and repeated STARTs
    /// begin.
    async fn run(&mut self) -> Result<(), Stopped> {
        let requirement = self.cx.regs(|regs| regs.clock_requirement());
        if let Some(what) = requirement {
            return Err(self.fault(what));
        }
        self.start().await?;
        while let Next::RepeatedStart = self.transfer().await? {
            self.repeated_start().await?;
        }
        self.stop().await
    }

    /// One transfer: the address and the NBYTES that follow, with reloads.
    async fn transfer(&mut self) -> Result<Next, Stopped> {
        let (cr2, address) = self.cx.regs(|regs| (regs.cr2, regs.address()));
        let read = cr2 & RD_WRN != 0;
        let acknowledged = self.send(address).await?;
        // "The START bit is reset by hardware when the target address is
        // sent on the bus, whatever the received acknowledge value."
        self.change(|regs, _| {
            regs.cr2 &= !START;
            regs.writing = !read && acknowledged;
            regs.to_load = regs.nbytes();
        });
        if !acknowledged {
            return self.nacked();
        }
        loop {
            let mut count = self.cx.regs(|regs| regs.nbytes());
            while count > 0 {
                count -= 1;
                let stop = self.cx.regs(|regs| regs.cr2 & STOP != 0);
                if read {
                    let last = (count == 0 && self.cx.regs(|regs| regs.cr2 & RELOAD == 0)) || stop;
                    self.byte_receive(last).await?;
                } else if !self.byte_send().await? {
                    return self.nacked();
                }
                if self.cx.regs(|regs| regs.cr2 & STOP != 0) && count > 0 {
                    return Ok(Next::Stop);
                }
            }
            let cr2 = self.cx.regs(|regs| regs.cr2);
            if cr2 & RELOAD != 0 {
                self.change(|regs, _| regs.tcr = true);
                self.stretch(|regs| !regs.tcr).await?;
                self.change(|regs, _| regs.to_load = regs.nbytes());
                continue;
            }
            if cr2 & AUTOEND != 0 {
                return Ok(Next::Stop);
            }
            self.change(|regs, _| {
                regs.tc = true;
                regs.writing = false;
            });
            self.stretch(|regs| !regs.tc).await?;
            return Ok(if self.cx.regs(|regs| regs.cr2 & STOP != 0) {
                Next::Stop
            } else {
                Next::RepeatedStart
            });
        }
    }

    /// A NACK received: NACKF, and a STOP.
    fn nacked(&self) -> Result<Next, Stopped> {
        self.change(|regs, _| {
            regs.nackf = true;
            regs.writing = false;
        });
        Ok(Next::Stop)
    }

    /// Take the next byte from I2C_TXDR, holding SCL low until there is
    /// one, and send it. Returns whether the target acknowledged it.
    async fn byte_send(&mut self) -> Result<bool, Stopped> {
        self.stretch(|regs| !regs.txe).await?;
        let byte = self.change(|regs, _| {
            regs.txe = true;
            regs.to_load -= 1;
            regs.txdr
        });
        self.send(byte).await
    }

    /// Receive a byte into I2C_RXDR, holding SCL low before the ninth clock
    /// while RXNE is set, and answer it with an ACK, or a NACK if `last`.
    async fn byte_receive(&mut self, last: bool) -> Result<(), Stopped> {
        let byte = self.receive().await?;
        self.stretch(|regs| !regs.rxne).await?;
        self.change(|regs, _| {
            regs.rxdr = byte;
            regs.rxne = true;
        });
        let last = last || self.cx.regs(|regs| regs.cr2 & STOP != 0);
        self.clock(last).await?;
        Ok(())
    }
}

/// The registers and flags.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was last told: see [`Regs::tell_gate`].
    told: Hold,
    /// What it does in Stop mode, as the gate knows it.
    in_stop: InStop,
    irq: u32,
    scl: Line,
    sda: Line,
    requests: Requests,
    /// On the STM32U5.
    autonomous: Option<Autonomous>,
    cr1: u32,
    cr2: u32,
    oar1: u32,
    oar2: u32,
    timingr: u32,
    timeoutr: u32,
    autocr: u32,
    txe: bool,
    rxne: bool,
    nackf: bool,
    stopf: bool,
    tc: bool,
    tcr: bool,
    busy: bool,
    rxdr: u8,
    txdr: u8,
    /// A write transfer is past its address: TXIS may be set.
    writing: bool,
    /// The target's ADDR, DIR and ADDCODE.
    addr: bool,
    dir: bool,
    addcode: u8,
    /// The target follows a transfer of another controller.
    following: bool,
    /// That is to another target, so it only waits for its end.
    ignoring: bool,
    /// The target sends: TXIS may be set.
    sending: bool,
    /// The bytes of the NBYTES still to be taken from I2C_TXDR.
    to_load: u32,
    /// HCLK cycles per I2CCLK period, from when PE was set.
    i2cclk: u64,
    variant: Variant,
    /// Counts PE being cleared, so that a run of the controller can tell that
    /// it was since the run began.
    enabled: u64,
    /// When the controller last released SDA in a STOP: the bus free time
    /// counts from there.
    free_at: u64,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    requested_before: bool,
    changed_at: u64,
}

/// HCLK cycles per period of the HSI, as an I2C of the STM32F3 starts on it.
fn hsi_periods(cx: &BusCx) -> Result<u64, PeripheralFault> {
    let clocks = &cx.shared::<Shared>().clocks;
    if !clocks.hsi_ready_at.is_some_and(|at| at <= cx.time()) {
        return Err(PeripheralFault::Unmodelled {
            what: "an I2C enabled (I2C_CR1 PE) while its I2CCLK, the HSI, is not ready",
        });
    }
    let hclk = clocks.hclk();
    if hclk < HSI_HZ || hclk % HSI_HZ != 0 {
        return Err(PeripheralFault::Unmodelled {
            what: "an I2C on the HSI with an HCLK that is not a multiple of its 8 MHz",
        });
    }
    Ok(hclk / HSI_HZ)
}

impl Regs {
    fn new(
        description: &PeripheralDescription,
        gate: Gate,
        irq: u32,
        scl: Line,
        sda: Line,
        requests: Requests,
    ) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            told: Hold::Idle,
            in_stop: InStop::default(),
            irq,
            scl,
            sda,
            requests,
            autonomous: None,
            cr1: 0,
            cr2: 0,
            oar1: 0,
            oar2: 0,
            timingr: 0,
            timeoutr: 0,
            autocr: 0,
            txe: true,
            rxne: false,
            nackf: false,
            stopf: false,
            tc: false,
            tcr: false,
            busy: false,
            rxdr: 0,
            txdr: 0,
            writing: false,
            addr: false,
            dir: false,
            addcode: 0,
            following: false,
            ignoring: false,
            sending: false,
            to_load: 0,
            i2cclk: 1,
            variant: Variant::C0G0,
            enabled: 0,
            free_at: 0,
            requested_before: false,
            changed_at: 0,
        }
    }

    fn nbytes(&self) -> u32 {
        (self.cr2 & NBYTES) >> 16
    }

    /// The address byte: SADD[7:1] and RD_WRN (section 25.9.2).
    fn address(&self) -> u8 {
        (self.cr2 & 0xFE) as u8 | u8::from(self.cr2 & RD_WRN != 0)
    }

    /// Whether the I2C would answer to an own address.
    fn listens(&self) -> bool {
        self.cr1 & PE != 0 && ((self.oar1 | self.oar2) & OA_EN != 0 || self.cr1 & GCEN != 0)
    }

    /// Take a write of I2C_OAR1 or I2C_OAR2, whose address "can be written only
    /// when" its enable bit is clear (sections 25.9.3 and 25.9.4).
    fn own_address_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let (oar, reserved, reserved_bit) = if offset == reg::OAR1 {
            (&mut self.oar1, OAR1_RESERVED, "a reserved bit of I2C_OAR1")
        } else {
            (&mut self.oar2, OAR2_RESERVED, "a reserved bit of I2C_OAR2")
        };
        if value & reserved != 0 {
            return Err(PeripheralFault::Unmodelled { what: reserved_bit });
        }
        if offset == reg::OAR1 && value & (OA_EN | OA1MODE) == OA_EN | OA1MODE {
            return Err(PeripheralFault::Unmodelled {
                what: "a 10-bit own address (I2C_OAR1 OA1MODE)",
            });
        }
        if *oar & OA_EN != 0 && (*oar ^ value) & !OA_EN != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "changing an own address while it is on (OA1EN, OA2EN)",
            });
        }
        *oar = value;
        Ok(())
    }

    fn txis(&self) -> bool {
        (self.writing && self.to_load > 0 || self.sending) && self.txe
    }

    fn isr(&self) -> u32 {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        bit(self.txe, TXE)
            | bit(self.txis(), TXIS)
            | bit(self.rxne, RXNE)
            | bit(self.nackf, NACKF)
            | bit(self.stopf, STOPF)
            | bit(self.tc, TC)
            | bit(self.tcr, TCR)
            | bit(self.busy, BUSY)
            | bit(self.addr, ADDR)
            | bit(self.dir, DIR)
            | u32::from(self.addcode) << 17
    }

    /// What section 25.4.3 asks of I2CCLK against I2C_TIMINGR, if the
    /// timing breaks it: tI2CCLK < (tLOW − tfilters) / 4 and tI2CCLK < tHIGH.
    fn clock_requirement(&self) -> Option<&'static str> {
        let presc = (self.timingr >> 28) + 1;
        let low = ((self.timingr & 0xFF) + 1) * presc;
        let high = ((self.timingr >> 8 & 0xFF) + 1) * presc;
        let filters = (self.cr1 & DNF) >> 8;
        if low <= 4 + filters {
            return Some("an SCL low time of four I2CCLK periods or less (RM0490 section 25.4.3)");
        }
        if high <= 1 {
            return Some("an SCL high time of one I2CCLK period (RM0490 section 25.4.3)");
        }
        None
    }

    /// Drive the DMA requests that changed: TXIS with TXDMAEN, and RXNE with
    /// RXDMAEN (section 25.7). Tell the gate, too.
    fn drive_requests(&mut self, cx: &mut BusCx) {
        let on = |bit: u32| self.cr1 & bit != 0;
        let levels = [self.txis() && on(TXDMAEN), self.rxne && on(RXDMAEN)];
        for (driver, drive) in self.requests.changes(levels) {
            cx.drive(driver, drive);
        }
        let event = self.tc && self.autocr & TCDMAEN != 0;
        let levels = [event || self.tcr && self.autocr & TCRDMAEN != 0, on(FMP)];
        if let Some(autonomous) = &mut self.autonomous {
            autonomous.drive(levels, cx);
        }
        self.tell_gate(cx);
    }

    // ---- the trigger ----

    /// Watch the trigger that I2C_AUTOCR selects, if PE and TRIGEN are set.
    fn trigger_select(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(autonomous) = &mut self.autonomous else { return Ok(()) };
        let is_on = self.cr1 & PE != 0 && self.autocr & TRIGEN != 0;
        let id = (self.autocr & TRIGSEL) >> TRIGSEL.trailing_zeros();
        autonomous.triggers.select(is_on.then_some((id, self.autocr & TRIGPOL != 0)), cx)
    }

    /// The net of the trigger that it watches.
    fn trigger(&self) -> Option<NetId> {
        self.autonomous.as_ref()?.triggers.net()
    }

    /// Take the trigger's edges up to now, one of which sets START. A transfer
    /// that `ended` now leaves no room for one.
    fn trigger_take(&mut self, ended: bool, cx: &mut BusCx) {
        let Some(autonomous) = &mut self.autonomous else { return };
        let taken = autonomous.triggers.take(cx).and_then(|taken| match taken {
            true if ended => Err(PeripheralFault::Unmodelled {
                what: "a trigger of an I2C while a transfer is under way (I2C_AUTOCR TRIGEN)",
            }),
            taken => Ok(taken),
        });
        match taken {
            Ok(true) => self.noting(cx.cycle, |regs| regs.cr2 |= START),
            Ok(false) => {}
            Err(fault) => cx.fault(fault),
        }
        self.tell_gate(cx);
    }

    /// Tell the gate what closing it would do to the I2C now, if that changed.
    fn tell_gate(&mut self, cx: &mut BusCx) {
        let hold = if self.cr1 & PE == 0 || (self.cr2 & START == 0 && !self.busy) {
            match self.trigger() {
                // RM0456 rev 7 section 65.4.16 has it ask for its clock at the
                // trigger.
                Some(_) => {
                    Hold::Unstoppable("stopping the clock of an I2C that waits for its trigger")
                }
                None => Hold::Idle,
            }
        } else if self.i2cclk > 1 && self.variant == Variant::F3 {
            Hold::Unstoppable(
                "stopping the clock of a busy I2C whose I2CCLK, the HSI, is slower than HCLK",
            )
        } else if self.i2cclk > 1 {
            Hold::Unstoppable("stopping the clock of a busy I2C with an APB prescaler above 1")
        } else {
            Hold::Working("an I2C controller")
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
        if matches!(self.variant, Variant::U5(_)) {
            self.clock_ask(cx);
        }
    }

    /// Tell the gate whether the I2C works in Stop mode, and needs its clock:
    /// RM0456 rev 7 section 65.4.16.
    fn clock_ask(&mut self, cx: &mut BusCx) {
        let works = self.cr1 & (PE | WUPEN) == PE | WUPEN;
        let has_transfer = self.cr2 & START != 0 || self.busy && !self.ignoring;
        let asks = works && (has_transfer || self.changes_request(cx.cycle));
        let since = self.in_stop.asks.unwrap_or(cx.time());
        let told = InStop { works, asks: asks.then_some(since), ..InStop::default() };
        gate::in_stop_tell(self.gate, &mut self.in_stop, told, cx);
    }

    /// Whether the interrupt request changes at the edge after `cycle`.
    fn changes_request(&self, cycle: u64) -> bool {
        self.changed_at >= cycle && self.request() != self.requested_before
    }

    /// Whether it asks for its clock at `cycle` until the interrupt request has
    /// changed.
    fn is_due(&self, cycle: u64) -> bool {
        self.in_stop.asks.is_some() && self.changes_request(cycle)
    }

    // ---- interrupts ----

    fn request(&self) -> bool {
        let on = |bits: u32| self.cr1 & bits != 0;
        (self.rxne && on(RXIE))
            || (self.txis() && on(TXIE))
            || (self.stopf && on(STOPIE))
            || ((self.tc || self.tcr) && on(TCIE))
            || (self.nackf && on(NACKIE))
            || (self.addr && on(ADDRIE))
    }

    /// Change something at `cycle`, keeping the interrupt request from
    /// before for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.request();
        let result = change(self);
        if self.request() != before && self.changed_at != cycle {
            self.requested_before = before;
            self.changed_at = cycle;
        }
        result
    }

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.request() } else { self.requested_before };
        if requested { 1 << self.irq } else { 0 }
    }

    // ---- registers ----

    fn access_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an I2C interface with its clock disabled in RCC",
            });
        }
        Ok(())
    }

    /// The reserved bits of the register at `offset`.
    fn reserved(&self, offset: u32) -> u32 {
        match offset {
            reg::CR1 if matches!(self.variant, Variant::U5(_)) => U5_CR1_RESERVED,
            reg::CR1 => CR1_RESERVED,
            reg::CR2 => CR2_RESERVED,
            reg::TIMINGR => TIMINGR_RESERVED,
            reg::ICR => ICR_RESERVED,
            reg::TXDR => TXDR_RESERVED,
            reg::AUTOCR => AUTOCR_RESERVED,
            _ => 0,
        }
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::OAR1 => self.oar1,
            reg::OAR2 => self.oar2,
            reg::TIMINGR => self.timingr,
            reg::TIMEOUTR => self.timeoutr,
            reg::ISR => self.isr(),
            reg::ICR | reg::PECR => 0,
            reg::RXDR => {
                if self.rxne {
                    self.rxne = false;
                    // The controller may be holding SCL low for this.
                    cx.wake();
                }
                u32::from(self.rxdr)
            }
            reg::TXDR => u32::from(self.txdr),
            reg::AUTOCR if matches!(self.variant, Variant::U5(_)) => self.autocr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// A change that sections 25.4.5 and 25.9 allow only while PE is clear.
    fn while_disabled(
        &self,
        old: u32,
        new: u32,
        what: &'static str,
    ) -> Result<(), PeripheralFault> {
        if self.cr1 & PE != 0 && old != new {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & self.reserved(reg::CR1) != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of I2C_CR1" });
        }
        if let Some(&(_, what)) = CR1_REFUSED.iter().find(|&&(bits, _)| value & bits != 0) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        if value & WUPEN != 0 {
            if !matches!(self.variant, Variant::U5(_)) {
                return Err(PeripheralFault::Unmodelled {
                    what: "I2C wake-up from Stop mode (WUPEN)",
                });
            }
            if value & DNF != 0 {
                // RM0456 rev 7 section 65.9.1: "WUPEN can be set only when
                // DNF[3:0] = 0000."
                return Err(PeripheralFault::Unmodelled {
                    what: "I2C_CR1's WUPEN set with a digital filter (DNF)",
                });
            }
        }
        let filters = DNF | ANFOFF;
        self.while_disabled(
            self.cr1 & filters,
            value & filters,
            "changing the I2C noise filters while PE is set",
        )?;
        let hsi = match self.variant {
            Variant::F3 if value & !self.cr1 & PE != 0 => Some(hsi_periods(cx)?),
            _ => None,
        };
        let old = self.cr1;
        self.cr1 = value;
        if (old ^ value) & PE != 0 {
            let on = value & PE != 0;
            let shared = cx.shared_mut::<Shared>();
            match self.variant {
                Variant::C0G0 | Variant::U5(_) => {
                    let apb = if let Variant::U5(apb) = self.variant { apb } else { Apb::One };
                    shared.clocks.pclk_hold(on);
                    // An I2C on SYSCLK counts each cycle of its clock domain.
                    self.i2cclk = match shared.gates.on_own_clock(self.gate) {
                        true => 1,
                        false => shared.clocks.divider(apb),
                    };
                }
                Variant::F3 => {
                    shared.clocks.hsi_hold(on);
                    self.i2cclk = hsi.unwrap_or(self.i2cclk);
                }
            }
            if !on {
                self.disable(cx);
            }
            self.trigger_select(cx)?;
        }
        self.addr &= value & ADDRACLR == 0;
        self.stopf &= value & STOPFACLR == 0;
        Ok(())
    }

    /// Clearing PE: release the lines, and put the flags and the control
    /// bits back (section 25.4.6).
    fn disable(&mut self, cx: &mut BusCx) {
        self.enabled += 1;
        cx.drive(self.scl.driver, Drive::HighZ);
        cx.drive(self.sda.driver, Drive::HighZ);
        self.cr2 &= !(START | STOP | NACK);
        self.txe = true;
        self.rxne = false;
        self.nackf = false;
        self.stopf = false;
        self.tc = false;
        self.tcr = false;
        self.busy = false;
        self.writing = false;
        self.addr = false;
        self.following = false;
        self.ignoring = false;
        self.sending = false;
    }

    fn cr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & CR2_RESERVED != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of I2C_CR2" });
        }
        if value & (ADD10 | HEAD10R) != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "I2C 10-bit addressing (ADD10, HEAD10R)",
            });
        }
        if value & PECBYTE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "SMBus packet error checking (PECBYTE)",
            });
        }
        let fixed = SADD | RD_WRN | NBYTES;
        if self.cr2 & START != 0 && (self.cr2 ^ value) & fixed != 0 {
            // Section 25.9.2: "Changing these bits when the START bit is set
            // is not allowed."
            return Err(PeripheralFault::Unmodelled {
                what: "changing SADD, RD_WRN or NBYTES while START is set",
            });
        }
        if value & STOP != 0 && !self.busy {
            return Err(PeripheralFault::Unmodelled {
                what: "setting STOP outside an I2C transfer",
            });
        }
        if value & START != 0 && self.following {
            return Err(PeripheralFault::Unmodelled {
                what: "setting START while another I2C controller has the bus",
            });
        }
        if value & STOP != 0 && self.following {
            return Err(PeripheralFault::Unmodelled {
                what: "setting STOP while the I2C is a target",
            });
        }
        if value & START != 0 && value & STOP != 0 && !(self.autonomous.is_some() && self.tc) {
            return Err(PeripheralFault::Unmodelled { what: "setting START and STOP together" });
        }
        // START, STOP and NACK stay set until the hardware clears them: writing
        // 0 has no effect. PE = 0 keeps NACK clear.
        let kept = self.cr2 & (START | STOP | NACK);
        let nbytes_written = value & NBYTES != 0;
        self.cr2 = value | kept;
        if self.cr1 & PE == 0 {
            self.cr2 &= !NACK;
        }
        if self.tcr && nbytes_written {
            self.tcr = false;
        }
        if self.tc && value & (START | STOP) != 0 {
            self.tc = false;
        }
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 => self.cr2_write(value)?,
            reg::OAR1 | reg::OAR2 => self.own_address_write(offset, value)?,
            reg::TIMINGR => {
                if value & TIMINGR_RESERVED != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of I2C_TIMINGR",
                    });
                }
                // Section 25.9.5: "This register must be configured when the
                // I2C peripheral is disabled (PE = 0)."
                self.while_disabled(self.timingr, value, "changing I2C_TIMINGR while PE is set")?;
                self.timingr = value;
            }
            reg::TIMEOUTR => {
                if value & TIMEOUT_EN != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "SMBus timeouts (TIMOUTEN, TEXTEN)",
                    });
                }
                self.timeoutr = value;
            }
            reg::ISR => {
                // Writing TXE flushes I2C_TXDR. TXIS takes a write only with
                // NOSTRETCH, which the model refuses. The rest is read-only.
                if value & TXE != 0 {
                    self.txe = true;
                }
            }
            reg::ICR => {
                if value & ICR_RESERVED != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "a reserved bit of I2C_ICR" });
                }
                self.nackf &= value & NACKCF == 0;
                self.stopf &= value & STOPCF == 0;
                if value & ADDRCF != 0 {
                    // Section 25.9.8: it "also clears the START bit".
                    self.addr = false;
                    self.cr2 &= !START;
                }
            }
            reg::PECR | reg::RXDR => {}
            reg::TXDR => {
                if value & TXDR_RESERVED != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "a reserved bit of I2C_TXDR" });
                }
                if !self.txe {
                    // Section 25.9.11: "These bits can be written only when
                    // TXE = 1."
                    return Err(PeripheralFault::Unmodelled {
                        what: "writing I2C_TXDR while TXE is clear",
                    });
                }
                self.txdr = value as u8;
                self.txe = false;
            }
            reg::AUTOCR if matches!(self.variant, Variant::U5(_)) => {
                self.autocr_write(value, cx)?;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn autocr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & AUTOCR_RESERVED != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of I2C_AUTOCR" });
        }
        // RM0456 rev 7 section 65.9.12: TRIGPOL and TRIGSEL "can be written
        // only when PE = 0".
        let trigger = TRIGPOL | TRIGSEL;
        self.while_disabled(
            self.autocr & trigger,
            value & trigger,
            "changing TRIGPOL or TRIGSEL of I2C_AUTOCR while PE is set",
        )?;
        let changed = self.autocr ^ value;
        self.autocr = value;
        if changed & TRIGEN != 0 { self.trigger_select(cx) } else { Ok(()) }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let word = Word::of(addr, size);
        let result = self.access_check(cx).and_then(|()| {
            let cycle = cx.cycle;
            self.noting(cycle, |regs| regs.register_read(word.addr - regs.base, cx))
        });
        self.drive_requests(cx);
        result.map(|value| word.read(value))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        let word = Word::of(addr, size);
        let offset = word.addr - self.base;
        let value = word.written_but(value, self.reserved(offset));
        let result = self.access_check(cx).and_then(|()| {
            let cycle = cx.cycle;
            self.noting(cycle, |regs| regs.register_write(offset, value, cx))
        });
        self.drive_requests(cx);
        result
    }
}

/// A byte or half-word access is the word that the APB bridge makes of it.
/// Each access drives the DMA requests that it changes.
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        // RM0490 rev 6 section 25.4.16, RM0444 rev 6 section 32.4.16 and RM0456
        // rev 7 section 65.4.16: with
        // WUPEN clear, "the I2C peripheral must be disabled before entering
        // Stop mode (PE = 0)".
        let is_on = self.cr1 & (PE | WUPEN) == PE;
        if mode.is_some() && cx.shared::<Shared>().standby.is_none() && is_on {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with the I2C on (I2C_CR1 PE), whose clock it stops",
            });
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        if matches!(self.variant, Variant::U5(_)) {
            shared.gates.in_stop_set(self.gate, InStop::default());
        }
        if self.cr1 & PE != 0 {
            match self.variant {
                Variant::C0G0 | Variant::U5(_) => shared.clocks.pclk_hold(false),
                Variant::F3 => shared.clocks.hsi_hold(false),
            }
        }
        self.clone_from(initial);
        self.trigger_select(cx)
    }
}

#[cfg(all(test, any(feature = "stm32c0", feature = "stm32u5")))]
mod testing;
#[cfg(all(test, feature = "stm32c0"))]
mod tests;
#[cfg(all(test, feature = "stm32u5"))]
mod u5_tests;
