//! The system configuration controller, SYSCFG, as on the STM32C0 and the
//! STM32G0: RM0490 rev 6 chapter 9 and RM0444 rev 6 chapter 8. The sections
//! below are RM0490's, unless they name RM0444.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function drives a net per pin remap, so
//! that the GPIO port and EXTI see a change of SYSCFG_CFGR1's PA11_RMP and
//! PA12_RMP, and the IRTIM's IR_OUT.
//!
//! PA11_RMP puts GPIO PA9 on the pin of PA11, and PA12_RMP GPIO PA10 on that
//! of PA12 (section 9.1.1, DS13867 rev 4 table 12 note 2). The pin of PA9 or
//! PA10, on the packages that have one, is then "forced to analog mode": no
//! GPIO drives it or reads it. GPIO PA11 or PA12 is left without a pin: it
//! reads 0 in GPIOA_IDR, and its output and pulls go nowhere, as on a revision
//! B STM32G071 on a NUCLEO-G071RB. The register write changes the port's
//! inputs in [`Shared`] at once, and the port drives the pins anew when the
//! net changes.
// TODO: measure on hardware: what the C0's GPIO PA11 and PA12 read while
// remapped (the model: 0, as the G071's).
//!
//! The Fm+ bits raise the drive of a pin (section 9.1.1): I2C_Pxy_FMP that of
//! the pin, and I2Cx_FMP that of all that are configured as the I2C's. SYSCFG
//! drives a net for each, which has the GPIO port drive the pin through a
//! stronger output (see [`crate::strength`]). LOCKUP_LOCK connects the core's
//! LOCKUP to the timers' break inputs (section 9.1.2). A lockup ends the run
//! with a fault in the model, so the break never comes into play, and the
//! bit is kept. Software sets it and only a reset clears it.
//!
//! The infrared interface IRTIM (chapter 21) is part of the model, as
//! SYSCFG_CFGR1 holds its settings. Its output IR_OUT is TIM17's CH1, the
//! carrier, NANDed with the envelope that IR_MOD selects, TIM16's CH1,
//! USART1's TX or USART2's TX, and inverted while IR_POL is set (figure 217).
//! The inputs are the signals that the timers and USARTs give their pins. An
//! input that is neither high nor low, such as a USART's TX while its
//! transmitter is off, leaves IR_OUT at a level nobody knows, unless the other
//! input is low. So does a timer channel whose output is disabled on the C0.
//! On the G0 it gives the IRTIM a low, as a revision B STM32G071 on a
//! NUCLEO-G071RB does with CC1E clear. IR_OUT follows its inputs at the cycle
//! they change, whether or not SYSCFG is clocked, as that chip's does with
//! SYSCFG's clock disabled in RCC_APBENR2.
// TODO: measure on hardware: what a disabled timer channel gives the C0's
// IRTIM, and what the G071's makes of forced outputs, which it does not NAND
// as RM0444 rev 6 figure 278 draws it.
//!
//! SYSCFG_ITLINEx shows the sources that request interrupt line x (sections
//! 9.1.4 to 9.1.30). A source's bit is set while it requests the line, that
//! is while its flag and the flag's interrupt enable are both set. A source
//! whose peripheral has no model, or refuses the enable, never does. The
//! peripheral of a line with several sources says which request it (see
//! [`microsim_core::peripheral::Peripheral::interrupt_sources`]), from the bit
//! that the chip's description gives its interrupt on. The chip has the
//! registers of the lines that its description gives SYSCFG.
//! The manual says only "set by hardware when there is corresponding interrupt
//! request pending and cleared by resetting the interrupt source flags in the
//! peripheral registers". A revision B STM32G071 on a NUCLEO-G071RB needs the
//! enable too: ITLINE16 shows TIM3's UIF only while UIE is set.
//!
//! MEM_MODE reads as the boot mode after reset, main flash (00) in the
//! model, which boots from nothing else (see [`crate::Config`]).
//!
//! The STM32G0's SYSCFG (see [`G0`]) has I2C3_FMP where the C0 has
//! I2C_PC14_FMP, and IR_MOD's 10 selects USART4 on a part with USART4 (RM0444
//! rev 6 section 8.1.1). BOOSTEN is kept: the model's analog switches work
//! whatever VDD. SYSCFG_CFGR2 has more locks, which are set by software and
//! cleared by a system reset (section 8.1.2). There are no parity or ECC
//! errors in the model, so SRAM_PARITY_LOCK and ECC_LOCK are kept, and
//! SRAM_PEF reads 0. It has no SYSCFG_CFGR3.
//!
//! UCPD1_STROBE and UCPD2_STROBE are taken. With its UCPD disabled, which it
//! always is, as UCPD has no model, a strobe disconnects the pull-downs on the
//! UCPD's CC1 and CC2 pins (section 8.1.1), PA8 and PB15 for UCPD1 and PD0 and
//! PD2 for UCPD2. CubeMX's HAL_MspInit strobes both. The model has no such
//! pull-downs. DS12232 rev 5 table 12, note 4, has one "might be present"
//! after reset, "depending on the voltage level" on PA9 or PC6, PA10 or PB0,
//! PD1 and PD3, the UCPD's dead-battery pins.
// TODO: measure on hardware: whether PA8 and PB15 have a pull-down after reset
// with PA9 and PA10 floating, high and low, and whether a system reset brings
// it back after a strobe.
//!
//! Not modelled, and a fault: accesses narrower than a word, which the APB
//! bridge would widen (RM0490 section 2.1, "AHB-to-APB bridge"), system
//! flash or SRAM at address 0 (MEM_MODE 01 and 11), the reserved IR_MOD
//! value 11, reserved bits, among them I2C2_FMP and I2C3_FMP on a chip
//! without the I2C and all of SYSCFG_CFGR3 on the STM32C031, and writes to
//! the interrupt line status registers, which are read-only. On the G0, so
//! is PVD_LOCK, as the PVD has no model.

use microsim_arm::fp_flags::{DZC, IDC, IOC, IXC, OFC, UFC};
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};

use crate::gate::Gate;
use crate::strength::{Pads, Strength};
use crate::{
    Context, Description, Model, ModelledRegister, Names, PeripheralDescription, Shared, gpio,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const CFGR1: u32 = 0x00;
    pub const CFGR2: u32 = 0x18;
    pub const CFGR3: u32 = 0x3C;
    /// SYSCFG_ITLINE0. That of line x is 4 × x after it.
    pub const ITLINE0: u32 = 0x80;
}

// SYSCFG_CFGR1, section 9.1.1.
pub const MEM_MODE: u32 = 0b11;
pub const PA11_RMP: u32 = 1 << 3;
pub const PA12_RMP: u32 = 1 << 4;
pub const IR_POL: u32 = 1 << 5;
pub const IR_MOD: u32 = 0b11 << 6;
/// I2C_PB6_FMP to I2C_PB9_FMP, I2C1_FMP, and I2C_PA9_FMP and I2C_PA10_FMP.
pub const FMP: u32 = 0b1101_1111 << 16;
pub const I2C2_FMP: u32 = 1 << 21;
/// I2C_PC14_FMP on the STM32C0.
pub const I2C_PC14_FMP: u32 = 1 << 24;
// The STM32G0's SYSCFG_CFGR1, RM0444 rev 6 section 8.1.1.
pub const BOOSTEN: u32 = 1 << 8;
pub const UCPD1_STROBE: u32 = 1 << 9;
pub const UCPD2_STROBE: u32 = 1 << 10;
pub const I2C3_FMP: u32 = 1 << 24;

// SYSCFG_CFGR2, section 9.1.2.
pub const LOCKUP_LOCK: u32 = 1 << 0;
// The STM32G0's SYSCFG_CFGR2, RM0444 rev 6 section 8.1.2.
pub const SRAM_PARITY_LOCK: u32 = 1 << 1;
pub const PVD_LOCK: u32 = 1 << 2;
pub const ECC_LOCK: u32 = 1 << 3;
pub const SRAM_PEF: u32 = 1 << 8;

/// What sets the SYSCFG of a family apart.
#[derive(Debug)]
pub struct Layout {
    /// The bits of SYSCFG_CFGR1 that every part of the family has.
    cfgr1: u32,
    /// The bits of SYSCFG_CFGR1 that a part has with a peripheral, by its name.
    cfgr1_with: &'static [(&'static str, u32)],
    /// The lock bits of SYSCFG_CFGR2, which software sets and a reset clears.
    locks: u32,
    /// SYSCFG_CFGR2 has SRAM_PEF.
    sram_pef: bool,
    /// The family has SYSCFG_CFGR3.
    cfgr3: bool,
    /// A timer channel whose output is disabled gives the IRTIM a low, rather
    /// than a level nobody knows.
    disabled_channel_low: bool,
}

/// The STM32C0's: RM0490 rev 6 sections 9.1.1 and 9.1.2.
pub const C0: Layout = Layout {
    cfgr1: MEM_MODE | PA11_RMP | PA12_RMP | IR_POL | IR_MOD | FMP | I2C_PC14_FMP,
    cfgr1_with: &[("I2C2", I2C2_FMP)],
    locks: LOCKUP_LOCK,
    sram_pef: false,
    cfgr3: true,
    disabled_channel_low: false,
};

/// The STM32G0's: RM0444 rev 6 sections 8.1.1 and 8.1.2. The bits of the
/// clamping diodes, SYSCFG_CFGR2's PxY_CDEN, are on no part that the model
/// has, table 1.
pub const G0: Layout = Layout {
    cfgr1: MEM_MODE
        | PA11_RMP
        | PA12_RMP
        | IR_POL
        | IR_MOD
        | BOOSTEN
        | UCPD1_STROBE
        | UCPD2_STROBE
        | FMP,
    cfgr1_with: &[("I2C2", I2C2_FMP), ("I2C3", I2C3_FMP)],
    locks: LOCKUP_LOCK | SRAM_PARITY_LOCK | PVD_LOCK | ECC_LOCK,
    sram_pef: true,
    cfgr3: false,
    // As a revision B STM32G071 on a NUCLEO-G071RB has it.
    disabled_channel_low: true,
};

/// The model of the STM32C0's SYSCFG.
pub const MODEL: Model =
    Model { add: c0_add, registers: REGISTERS, signals: &[], optional: ITLINES, unraised: &[] };

/// The model of the STM32G0's SYSCFG, which has no SYSCFG_CFGR3.
pub const G0_MODEL: Model =
    Model { add: g0_add, registers: G0_REGISTERS, signals: &[], optional: ITLINES, unraised: &[] };

fn c0_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add(&C0, description, chip, cx);
}

fn g0_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add(&G0, description, chip, cx);
}

/// The registers of SYSCFG that the model implements, with the reset values
/// of section 9.1. MEM_MODE's is the boot mode's, and the model boots from
/// main flash.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR3", offset: reg::CFGR3, reset: Some(0) },
];

/// The STM32G0's, with the reset values of RM0444 rev 6 section 8.1.
pub const G0_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
];

/// SYSCFG_ITLINE0 to SYSCFG_ITLINE31, of which the model implements those
/// that the chip's description has: a part has a register for each line
/// with a source on it.
pub const ITLINES: &[ModelledRegister] = &[
    itline_register("ITLINE0", 0),
    itline_register("ITLINE1", 1),
    itline_register("ITLINE2", 2),
    itline_register("ITLINE3", 3),
    itline_register("ITLINE4", 4),
    itline_register("ITLINE5", 5),
    itline_register("ITLINE6", 6),
    itline_register("ITLINE7", 7),
    itline_register("ITLINE8", 8),
    itline_register("ITLINE9", 9),
    itline_register("ITLINE10", 10),
    itline_register("ITLINE11", 11),
    itline_register("ITLINE12", 12),
    itline_register("ITLINE13", 13),
    itline_register("ITLINE14", 14),
    itline_register("ITLINE15", 15),
    itline_register("ITLINE16", 16),
    itline_register("ITLINE17", 17),
    itline_register("ITLINE18", 18),
    itline_register("ITLINE19", 19),
    itline_register("ITLINE20", 20),
    itline_register("ITLINE21", 21),
    itline_register("ITLINE22", 22),
    itline_register("ITLINE23", 23),
    itline_register("ITLINE24", 24),
    itline_register("ITLINE25", 25),
    itline_register("ITLINE26", 26),
    itline_register("ITLINE27", 27),
    itline_register("ITLINE28", 28),
    itline_register("ITLINE29", 29),
    itline_register("ITLINE30", 30),
    itline_register("ITLINE31", 31),
];

/// SYSCFG_ITLINEx, `name`, of interrupt line `line`, which resets to 0.
const fn itline_register(name: &'static str, line: u32) -> ModelledRegister {
    ModelledRegister { name, offset: reg::ITLINE0 + 4 * line, reset: Some(0) }
}

/// The lines of the SYSCFG_ITLINEx that `description` has.
fn lines(description: &PeripheralDescription) -> Vec<u32> {
    let names = description.registers.iter().map(|register| register.name.as_str());
    names.filter_map(|name| name.strip_prefix("ITLINE")?.parse().ok()).collect()
}

/// A bit of SYSCFG_CFGR1 that puts a GPIO on the pin of another of the same
/// port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Remap {
    /// The bit's name, such as `"PA11_RMP"`.
    pub name: &'static str,
    pub bit: u32,
    pub port: char,
    /// The GPIO that loses its pin, such as 11 for PA11.
    pub pin: usize,
    /// The GPIO that takes the pin over, such as 9 for PA9.
    pub gpio: usize,
}

impl Remap {
    /// The name of the net that is high while the remap is on, such as
    /// `"SYSCFG_PA11_RMP"`.
    pub fn signal(&self) -> String {
        format!("SYSCFG_{}", self.name)
    }
}

/// The remaps of section 9.1.1.
pub const REMAPS: &[Remap] = &[
    Remap { name: "PA11_RMP", bit: PA11_RMP, port: 'A', pin: 11, gpio: 9 },
    Remap { name: "PA12_RMP", bit: PA12_RMP, port: 'A', pin: 12, gpio: 10 },
];

/// The kind of output of a pin in Fast-mode Plus.
const FM_PLUS: &[&str] = &["FM_plus"];

/// What the Fm+ bits of SYSCFG_CFGR1 make stronger, section 9.1.1. The signal
/// is `SYSCFG_` and the bit's name.
///
/// The bit of a pin "enables I2C Fm+ driving capability on" the pin, which the
/// manual only describes for "a GPIO y used as I2Cx".
// TODO: measure on hardware: whether it does so for a pin used as anything
// else (the model: it does).
pub const FAST_MODE_PLUS: &[Strength] = &[
    fast_mode_plus("SYSCFG_I2C_PB6_FMP", Pads::Named("PB6")),
    fast_mode_plus("SYSCFG_I2C_PB7_FMP", Pads::Named("PB7")),
    fast_mode_plus("SYSCFG_I2C_PB8_FMP", Pads::Named("PB8")),
    fast_mode_plus("SYSCFG_I2C_PB9_FMP", Pads::Named("PB9")),
    fast_mode_plus("SYSCFG_I2C1_FMP", Pads::Carrying(&["I2C1_SCL", "I2C1_SDA"])),
    fast_mode_plus("SYSCFG_I2C2_FMP", Pads::Carrying(&["I2C2_SCL", "I2C2_SDA"])),
    fast_mode_plus("SYSCFG_I2C_PA9_FMP", Pads::Named("PA9")),
    fast_mode_plus("SYSCFG_I2C_PA10_FMP", Pads::Named("PA10")),
    fast_mode_plus("SYSCFG_I2C_PC14_FMP", Pads::Named("PC14")),
];

/// What the Fm+ bits of the STM32G0's SYSCFG_CFGR1 make stronger, RM0444 rev 6
/// section 8.1.1: as on the STM32C0, but I2C3_FMP at bit 24.
pub const G0_FAST_MODE_PLUS: &[Strength] = &[
    fast_mode_plus("SYSCFG_I2C_PB6_FMP", Pads::Named("PB6")),
    fast_mode_plus("SYSCFG_I2C_PB7_FMP", Pads::Named("PB7")),
    fast_mode_plus("SYSCFG_I2C_PB8_FMP", Pads::Named("PB8")),
    fast_mode_plus("SYSCFG_I2C_PB9_FMP", Pads::Named("PB9")),
    fast_mode_plus("SYSCFG_I2C1_FMP", Pads::Carrying(&["I2C1_SCL", "I2C1_SDA"])),
    fast_mode_plus("SYSCFG_I2C2_FMP", Pads::Carrying(&["I2C2_SCL", "I2C2_SDA"])),
    fast_mode_plus("SYSCFG_I2C_PA9_FMP", Pads::Named("PA9")),
    fast_mode_plus("SYSCFG_I2C_PA10_FMP", Pads::Named("PA10")),
    fast_mode_plus("SYSCFG_I2C3_FMP", Pads::Carrying(&["I2C3_SCL", "I2C3_SDA"])),
];

const fn fast_mode_plus(signal: &'static str, pads: Pads) -> Strength {
    Strength { signal, pads, kinds: FM_PLUS }
}

/// The bit of SYSCFG_CFGR1 of the first of [`FAST_MODE_PLUS`]. The others
/// follow it.
const FIRST_FMP: u32 = 16;

/// The remaps of `chip`, which are those of its family if it has a SYSCFG.
pub fn remaps(chip: &Description) -> &'static [Remap] {
    let syscfg = chip.peripherals.iter().any(|peripheral| peripheral.kind == "syscfg");
    if syscfg { chip.family.remaps } else { &[] }
}

/// The IRTIM's output, as routes name it.
pub const IR_OUT: &str = "IR_OUT";
/// The IRTIM's carrier, chapter 21.
const CARRIER: &str = "TIM17_CH1";
/// The IRTIM's envelopes, in the order of IR_MOD's values, on a part with
/// USART4 and on one without (RM0490 rev 6 section 9.1.1). RM0444 rev 6
/// section 8.1.1 has USART4 for IR_MOD 10 on the STM32G071, G081, G0B1 and
/// G0C1, which table 1 gives USART4, and USART2 on the others.
fn envelopes(chip: &Description) -> [&'static str; 3] {
    let usart = if chip.peripheral("USART4").is_some() { "USART4_TX" } else { "USART2_TX" };
    ["TIM16_CH1", "USART1_TX", usart]
}

/// The nets of the IRTIM.
#[derive(Clone, Copy)]
struct Irtim {
    /// SYSCFG's driver of IR_OUT.
    output: DriverId,
    carrier: NetId,
    envelopes: [NetId; 3],
}

/// IR_OUT for the levels of the carrier and the envelope, with IR_POL
/// `inverted`, as in RM0490 rev 6 figure 217: a NAND gate, then an XOR with
/// IR_POL.
fn ir_out(carrier: Level, envelope: Level, inverted: bool) -> Drive {
    let nand = match (carrier.bit(), envelope.bit()) {
        (Some(false), _) | (_, Some(false)) => true,
        (Some(true), Some(true)) => false,
        _ => return Drive::Unknown,
    };
    if nand == inverted { Drive::Low } else { Drive::High }
}

/// Add SYSCFG, with a net for each remap, and the IRTIM if a pin can carry
/// IR_OUT.
pub fn add(
    layout: &'static Layout,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let remaps = REMAPS
        .iter()
        .map(|remap| {
            let net = cx.signal(&remap.signal());
            let driver = cx.sim.driver_add(net, INTERNAL);
            let now = cx.sim.now();
            cx.sim.nets_mut().drive(driver, Drive::Low, now);
            (*remap, driver)
        })
        .collect();
    // The family's strengths are what its Fm+ bits make stronger, from bit 16
    // on.
    let fast = chip.family.strengths.iter().map(|strength| {
        let net = cx.signal(strength.signal);
        cx.sim.driver_add(net, INTERNAL)
    });
    let fast = fast.collect();
    let irtim = if chip.routes.iter().any(|route| route.signal == IR_OUT) {
        let output = cx.signal(IR_OUT);
        let output = cx.sim.driver_add(output, INTERNAL);
        let carrier = cx.signal(CARRIER);
        let envelopes = envelopes(chip).map(|signal| cx.signal(signal));
        Some(Irtim { output, carrier, envelopes })
    } else {
        None
    };
    let with = layout.cfgr1_with.iter().filter(|(name, _)| chip.peripheral(name).is_some());
    let cfgr1_bits = with.fold(layout.cfgr1, |bits, (_, bit)| bits | bit);
    let regs = Regs {
        layout,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        cfgr1_bits,
        remaps,
        fast,
        irtim,
        lines: lines(description),
        cfgr1: 0,
        cfgr2: 0,
    };
    // Each run of its registers, as on the STM32G0, where it shares its block
    // with VREFBUF and COMP.
    cx.add(description, Async::new(regs, behaviour));
}

/// Drive the nets of the remaps and of Fm+ as SYSCFG_CFGR1 says, and IR_OUT as
/// that and the IRTIM's inputs say, again after each write and each change of
/// an input in use.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (cfgr1, irtim, low) =
            cx.regs(|regs| (regs.cfgr1, regs.irtim, regs.layout.disabled_channel_low));
        let (remaps, fast) = cx.regs(|regs| (regs.remaps.clone(), regs.fast.clone()));
        for (remap, driver) in remaps {
            cx.drive(driver, if cfgr1 & remap.bit != 0 { Drive::High } else { Drive::Low });
        }
        for (bit, driver) in fast.into_iter().enumerate() {
            let on = cfgr1 >> (FIRST_FMP + bit as u32) & 1 != 0;
            cx.drive(driver, if on { Drive::High } else { Drive::Low });
        }
        let mut waits = vec![cx.written()];
        if let Some(irtim) = irtim {
            // The reserved value 11 is refused.
            let mode = ((cfgr1 & IR_MOD) >> IR_MOD.trailing_zeros()) as usize;
            let envelope = irtim.envelopes[mode];
            // A timer's channel that nothing drives, its output disabled,
            // gives the G0's IRTIM a low.
            let timer = |net| match cx.level(net) {
                Level::Floating if low => Level::Low,
                level => level,
            };
            let envelope_level = if mode == 0 { timer(envelope) } else { cx.level(envelope) };
            let level = ir_out(timer(irtim.carrier), envelope_level, cfgr1 & IR_POL != 0);
            cx.drive(irtim.output, level);
            waits.extend([cx.changed(irtim.carrier), cx.changed(envelope)]);
        }
        first(waits).await;
    }
}

/// The registers.
#[derive(Clone)]
pub struct Regs {
    layout: &'static Layout,
    base: u32,
    names: Names,
    gate: Gate,
    /// The bits of SYSCFG_CFGR1 that the chip has.
    cfgr1_bits: u32,
    /// Each remap, with the driver of its net.
    remaps: Vec<(Remap, DriverId)>,
    /// The drivers of the signals of the layout's Fm+ bits.
    fast: Vec<DriverId>,
    /// The IRTIM, if a pin can carry IR_OUT.
    irtim: Option<Irtim>,
    /// The lines of the SYSCFG_ITLINEx that the chip has.
    lines: Vec<u32>,
    cfgr1: u32,
    cfgr2: u32,
}

impl Regs {
    /// The line of the SYSCFG_ITLINEx at `offset`, if the chip has that
    /// register.
    fn itline(&self, offset: u32) -> Option<u32> {
        let after = offset.checked_sub(reg::ITLINE0).filter(|after| after % 4 == 0)?;
        self.lines.iter().copied().find(|&line| line == after / 4)
    }

    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "SYSCFG with its clock disabled in RCC_APBENR2",
            });
        }
        if size != Size::Word {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to SYSCFG narrower than a word, which the APB bridge widens",
            });
        }
        Ok(())
    }

    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        Ok(match offset {
            reg::CFGR1 => self.cfgr1,
            reg::CFGR2 => self.cfgr2,
            reg::CFGR3 if self.layout.cfgr3 => 0,
            offset => match self.itline(offset) {
                Some(line) => cx.interrupt_sources(line).expect("SYSCFG reads the sources"),
                None => return Err(self.names.no_model(offset)),
            },
        })
    }

    fn register_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        match offset {
            reg::CFGR1 => self.cfgr1_write(value, cx)?,
            reg::CFGR2 => self.cfgr2_write(value)?,
            reg::CFGR3 if self.layout.cfgr3 => {
                // Section 9.1.3: for products not listed in a bitfield's
                // conditions, "consider the bitfield as reserved and keep it
                // at its reset value". None lists the STM32C031.
                if value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of SYSCFG_CFGR3",
                    });
                }
            }
            offset if self.itline(offset).is_some() => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a write to SYSCFG_ITLINEx, which is read-only",
                });
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn cfgr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let pef = if self.layout.sram_pef { SRAM_PEF } else { 0 };
        if value & !(self.layout.locks | pef) != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of SYSCFG_CFGR2" });
        }
        if value & PVD_LOCK != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "locking the PVD, which has no model (SYSCFG_CFGR2 PVD_LOCK)",
            });
        }
        // RM0490 rev 6 section 9.1.2: LOCKUP_LOCK "is set by software and
        // cleared by system reset", as RM0444 rev 6 section 8.1.2 has each
        // lock. SRAM_PEF is never set, and writing 1 clears it.
        self.cfgr2 |= value & self.layout.locks;
        Ok(())
    }

    fn cfgr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !self.cfgr1_bits != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of SYSCFG_CFGR1" });
        }
        if value & IR_MOD == IR_MOD {
            return Err(PeripheralFault::Unmodelled {
                what: "the reserved IR_MOD value 11 in SYSCFG_CFGR1",
            });
        }
        // Section 9.1.1: "x0: Main flash memory", "01: System flash memory",
        // "11: Embedded SRAM".
        if value & 1 != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "system flash or SRAM at address 0 (SYSCFG_CFGR1 MEM_MODE)",
            });
        }
        self.remap(value, cx);
        Ok(())
    }

    /// Take a new SYSCFG_CFGR1, and move the GPIOs whose remap it changes.
    fn remap(&mut self, value: u32, cx: &mut BusCx) {
        let changed = self.cfgr1 ^ value;
        self.cfgr1 = value;
        let shared = cx.shared_mut::<Shared>();
        for (remap, _) in self.remaps.iter().filter(|(remap, _)| changed & remap.bit != 0) {
            if let Some(inputs) = shared.inputs.get_mut(&remap.port) {
                gpio::remap(inputs, remap, value & remap.bit != 0);
            }
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.register_read(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.register_write(addr, size, value, cx)
    }
}

impl Registers for Regs {
    fn reads_interrupt_sources(&self) -> bool {
        true
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.remap(initial.cfgr1, cx);
        self.clone_from(initial);
        Ok(())
    }
}

/// The flag of FPSCR that each bit of FPU_IE enables onto the FPU interrupt of
/// the STM32F3 and U5, from FPU_IE[0] (RM0316 rev 10 section 12.1.1 and RM0456
/// rev 7 section 15.3.3).
const FPU_IE_FLAGS: [u32; 6] = [IOC, DZC, UFC, OFC, IDC, IXC];

/// Whether one of `flags`, FPSCR's, is set that `fpu_ie` enables.
fn fpu_requests(fpu_ie: u32, flags: u32) -> bool {
    let enabled = (0..6).filter(|bit| fpu_ie >> bit & 1 != 0);
    enabled.fold(0, |enabled, bit| enabled | FPU_IE_FLAGS[bit]) & flags != 0
}

pub mod f3;
#[cfg(feature = "stm32f4")]
pub mod f4;
#[cfg(feature = "stm32u5")]
pub mod u5;

#[cfg(all(test, feature = "stm32c0"))]
mod tests;

#[cfg(all(test, feature = "stm32c0"))]
mod irtim_tests;

#[cfg(all(test, feature = "stm32c0"))]
mod itline_tests;

#[cfg(all(test, feature = "stm32g0"))]
mod g0_tests;
