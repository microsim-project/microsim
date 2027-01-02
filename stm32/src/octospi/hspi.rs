//! The Hexadeca-SPI interface of the STM32U59x and STM32U5Ax, HSPI1: RM0456 rev
//! 7 chapter 30.
//!
//! It is an OCTOSPI with more lines: see [the module above](super) for what it
//! does. What it has besides:
//!
//! - 16 lines for the data of a command, IO0 to IO15, with DQS0 for the lower
//!   eight and DQS1 for the upper. A cycle of CLK then has four bytes. The
//!   other phases are on up to eight lines.
//! - The memory type of AP Memory, which has its own order of address bits on
//!   16 lines.
//! - A FIFO of 64 bytes.
//! - A CLK of up to 160 MHz, which may be the kernel clock itself.
//! - DLLs that have the outputs at double transfer rate change a quarter of a
//!   cycle after an edge of CLK, and sample what DQS strobes as much later. The
//!   model has them from the times in the datasheet.
//!
//! It has neither an OCTOSPIM before it nor a delay block or an OTFDEC, and no
//! SIOO. Its window is the 256 Mbytes from 0xA000_0000.
//!
//! The manual says that the HSPI "considers that each address corresponds to an
//! 8-bit value", and that bit 10 and those above it are shifted for an AP
//! Memory on 16 lines. The model takes it that a word's address is that of its
//! first byte, halved, and then shifted there.
// TODO: measure the address on hardware.
//!
//! The HSPI calibrates its DLLs at the first command after a reset, or after a
//! write of DCR2 or CCR. The manual does not say how long that takes, and the
//! model has it take no time.
// TODO: measure on hardware how long BUSY is set for it.
//!
//! TCF is set at the edge of the kernel clock before NCS rises, which without a
//! division of that clock is half a cycle before.
//!
//! Not modelled, and a fault, besides what the OCTOSPI does not have:
//!
//! - data on 16 lines at single transfer rate, for a memory type other than AP
//!   Memory's, or on HyperBus
//! - a read at double transfer rate without DQS, and a write of CALMR, CALSOR
//!   or CALSIR, as no document gives the unit of these delays. After a
//!   calibration CALFCR, CALSOR and CALSIR have values in the same unit, and a
//!   read of them is a fault too.
//! - a CLK that is faster than HCLK, which the manual rules out.
//!
//! The model does not check for the errata of ES0553 rev 6 sections 2.6.4, in
//! which a write beyond the end of the memory may have the HSPI hang instead of
//! a bus error, and 2.6.8, in which an abort leaves out a bus error.

use microsim_core::PeripheralFault;
use microsim_core::sim::Time;

use super::timeline::{Outputs, Timeline};
use super::{
    CR_BITS, CR_IDLE, DHQC, DLYBYP, Interface, MAXTRAN, MSEL, Pins, Regs, SIOO, refused, reg,
    register, undefined,
};
use crate::late::{self, Delay};
use crate::{
    Context, Description, Direction, ModelledRegister, PeripheralDescription, input_signal,
};

const CALFCR: u32 = 0x210;
const CALMR: u32 = 0x218;
const CALSOR: u32 = 0x220;
const CALSIR: u32 = 0x228;

/// The registers that an OCTOSPI does not have: sections 30.7.28 to 30.7.31.
pub const REGISTERS: &[ModelledRegister] = &[
    register("CALFCR", CALFCR),
    register("CALMR", CALMR),
    register("CALSOR", CALSOR),
    register("CALSIR", CALSIR),
];

/// The signals that the model has. NCLK is for HyperBus.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("NCS", Direction::Out),
    ("CLK", Direction::Out),
    ("DQS0", Direction::Both),
    ("DQS1", Direction::Both),
    ("IO0", Direction::Both),
    ("IO1", Direction::Both),
    ("IO2", Direction::Both),
    ("IO3", Direction::Both),
    ("IO4", Direction::Both),
    ("IO5", Direction::Both),
    ("IO6", Direction::Both),
    ("IO7", Direction::Both),
    ("IO8", Direction::Both),
    ("IO9", Direction::Both),
    ("IO10", Direction::Both),
    ("IO11", Direction::Both),
    ("IO12", Direction::Both),
    ("IO13", Direction::Both),
    ("IO14", Direction::Both),
    ("IO15", Direction::Both),
];

/// MSEL\[1:0\] of HSPI_CR, section 30.7.1, whose lower bit is in
/// [`MSEL`](super::MSEL) too.
const MSEL_BOTH: u32 = 0b11 << 30;
const FTHRES: u32 = 0x3F << 8;

/// Sections 30.4.9 and 30.7.
const HSPI: Interface = Interface {
    fifo: 64,
    cr: CR_BITS | FTHRES | MSEL_BOTH,
    cr_idle: CR_IDLE | MSEL | MSEL_BOTH,
    threshold: FTHRES,
    lacks: &[
        (reg::DCR1, DLYBYP),
        (reg::DCR3, MAXTRAN),
        (reg::CCR, SIOO),
        (reg::TCR, DHQC),
        (reg::WPTCR, DHQC),
    ],
};

/// Where the memory is in memory-mapped mode: table 6.
pub const WINDOW: u32 = 0xA000_0000;

/// What only the HSPI has.
#[derive(Clone, Debug)]
pub(super) struct State {
    /// How long after a quarter of a cycle after an edge of CLK an output is
    /// valid: tv(OUT).
    pub valid: Time,
    /// The DLLs were calibrated since the reset.
    pub is_calibrated: bool,
}

/// Add the HSPI, with its signals and the window of memory-mapped mode.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let outputs = SIGNALS.iter().map(|(signal, _)| cx.signal(&format!("{name}_{signal}")));
    let nets: Vec<_> = outputs.collect();
    let inputs = SIGNALS[2..].iter();
    let inputs = inputs.map(|(signal, _)| cx.signal(&format!("{name}_{}", input_signal(signal))));
    let mut strobes: Vec<_> = inputs.collect();
    let inputs = strobes.split_off(2);
    let pins = Pins {
        clk_out: nets[1],
        outputs: Outputs::Timeline(Timeline::new(cx.sim, name, &nets)),
        inputs,
        strobes,
        delay: late::Shared::default(),
    };
    let valid = *cx.times.get("tv(OUT)").expect("the description has the HSPI's tv(OUT)");
    let mut regs = Regs::new(description, &HSPI, WINDOW, None, pins, cx);
    regs.hspi = Some(State { valid, is_calibrated: false });
    regs.add(description, cx);
}

/// `value` as HSPI_CR takes it: bit 30 "is mirrored in bit 7" (section 30.7.1),
/// and both have to be written as 0 to clear it (ES0553 rev 6 section 2.6.7).
pub(super) fn cr_mirror(value: u32) -> u32 {
    const MIRRORED: u32 = 1 << 30 | MSEL;
    if value & MIRRORED == 0 { value } else { value | MIRRORED }
}

/// What goes out on 16 lines as the address of the byte at `address`: that of
/// its word, with the bits from bit 10 up shifted to the left by one (section
/// 30.7.2, MTYP).
pub(super) fn word_address(address: u32) -> u32 {
    let word = address >> 1;
    word & 0x3FF | word >> 10 << 11
}

/// Check an indirect write to `address` of `bytes` bytes.
pub(super) fn write_check(address: u32, bytes: Option<u64>) -> Result<(), PeripheralFault> {
    let is_within = |bytes| u64::from(address) + bytes <= 1 << 28;
    if bytes.is_some_and(is_within) {
        return Ok(());
    }
    undefined(
        "an HSPI's indirect write beyond 256 Mbytes, which may hang it (ES0553 rev 6 section 2.6.6)",
    )
}

/// The fastest CLK in the voltage range `range`: DS13543 rev 3 tables 143 to
/// 145. They have ranges 1 and 4 alone. The model takes the limit of range 1
/// for 2 and 3.
pub(super) fn fastest(range: usize) -> u64 {
    if range == 4 { 25_000_000 } else { 160_000_000 }
}

/// Whether the tables have times of their own for a CLK that is the kernel
/// clock: "(prescaler = 0) with F(CLK) < 50 MHz".
fn is_slow(period: Time, is_undivided: bool) -> bool {
    is_undivided && period > Time::from_ns(20)
}

/// When the outputs change after an edge of CLK, which has the period `period`,
/// at double transfer rate: DS13543 rev 3 tables 144 and 145. `valid` is from a
/// quarter of a cycle on, in range 1.
pub(super) fn delay(range: usize, period: Time, is_undivided: bool, valid: Time) -> Delay {
    let quarter = period.as_ps() / 4;
    let [hold, valid] = match range {
        4 => [quarter - 2_000, quarter + 3_000],
        _ if is_slow(period, is_undivided) => [4_750, 6_500],
        _ => [quarter.saturating_sub(1_000), quarter + valid.as_ps()],
    };
    Delay { hold: Time::from_ps(hold), valid: Time::from_ps(valid) }
}

/// From where and until where after an edge of DQS its data may not change, in
/// ps: -tsr(DQ) and thr(DQ) of DS13543 rev 3 table 145.
pub(super) fn strobe(range: usize, period: Time, is_undivided: bool) -> [u64; 2] {
    let quarter = period.as_ps() / 4;
    match range {
        4 => [0, 11_500],
        _ if is_slow(period, is_undivided) => [6_500, 6_000],
        _ => [quarter.saturating_sub(1_000), quarter + 500],
    }
}

impl Regs {
    /// Read a register of the calibration.
    pub(super) fn calibration_read(&self, offset: u32) -> Result<u32, PeripheralFault> {
        let Some(State { is_calibrated, .. }) = self.hspi else {
            return Err(self.names.no_model(offset));
        };
        match offset {
            CALMR => Ok(0),
            CALFCR | CALSOR | CALSIR if !is_calibrated => Ok(0),
            CALFCR | CALSOR | CALSIR => refused(
                "an HSPI's calibration value (CALFCR, CALSOR, CALSIR), whose unit no document \
                 gives",
            ),
            _ => Err(self.names.no_model(offset)),
        }
    }

    /// Write one, while BUSY is clear.
    pub(super) fn calibration_write(&self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        match offset {
            _ if self.hspi.is_none() => Err(self.names.no_model(offset)),
            // Read-only.
            CALFCR => Ok(()),
            CALMR if value == 0 => Ok(()),
            CALMR | CALSOR | CALSIR => refused(
                "setting a delay of an HSPI (CALMR, CALSOR, CALSIR), whose unit no document gives",
            ),
            _ => Err(self.names.no_model(offset)),
        }
    }
}
