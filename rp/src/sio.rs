//! The SIO, the single-cycle IO block: RP2040 datasheet section 2.3.1, and
//! section 3.1 of the RP2350's.
//!
//! It is on the I/O port of both processors. The registers of the pins and the
//! spinlocks are the same for both. CPUID, the FIFOs between the processors, in
//! [`fifo`], the integer divider, in [`divider`], and the interpolators, in
//! [`interpolator`], are each processor's own at the same addresses. The RP2350
//! has no divider. It has the doorbells, in [`doorbell`], and the platform
//! timer of RISC-V, in [`platform`]. Of two
//! accesses in one cycle the SIO takes that of core 0 first (sections 2.3.1.2
//! and 2.3.1.3).
//!
//! GPIO_IN reads the pins of the user bank through their pads, see
//! [`crate::pad`]: "the input is always connected, so software can check
//! the state of GPIOs at any time" (table 283). GPIO_OUT and GPIO_OE give
//! the pins their output levels and output enables, which reach a pin
//! that has the SIO as its function (section 2.3.1.2). The GPIO_HI
//! registers are the same for the pins of the QSPI bank.
//!
//! On the RP2350 the GPIO_HI registers have GPIO32 to GPIO47 too, and the USB
//! controller's DP and DM. Those two have no model. They read as 0, as they are
//! no GPIOs after reset, and what makes them GPIOs is a register of the USB
//! controller, which has no model either (USBPHY_AS_GPIO of USB_MUXING, table
//! 1322 of its datasheet). Setting their level or output enable is a fault, and
//! so is setting that of a pin that the package does not have.
//!
//! A spinlock is claimed by a read and released by a write (section
//! 2.3.1.3). On every revision of the RP2350 a write to one of the registers
//! from 0x180 on releases the spinlock 0x80 below it too (erratum RP2350-E2).
//! That is a finding if the lock was claimed.
//!
//! Of the RP2350's the TMDS encoders and the Non-secure SIO have no model, and
//! so PERI_NONSEC, which gives that a core's interpolators and encoder, takes
//! only 0.

mod divider;
mod doorbell;
mod fifo;
mod interpolator;
mod platform;

use std::task::Waker;

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset};

use self::divider::Divider;
use self::doorbell::Doorbells;
use self::fifo::Fifos;
use self::interpolator::Interpolator;
use self::platform::Platform;
use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::pad::Pad;
use crate::pio::just_before;
use crate::wake::Wake;

const CPUID: u32 = 0x000;
const GPIO_IN: u32 = 0x004;
const GPIO_HI_IN: u32 = 0x008;
/// The outputs' registers, from GPIO_OUT to GPIO_HI_OE_XOR. See [`Output`].
const GPIO_OUT: u32 = 0x010;
const GPIO_HI_OE_XOR: u32 = 0x04C;
const SPINLOCK_ST: u32 = 0x05C;
const SPINLOCK0: u32 = 0x100;
const SPINLOCK31: u32 = 0x17C;
/// PERI_NONSEC (table 78): TMDS, INTERP1 and INTERP0.
const PERI_NONSEC: u32 = 0x190;
const PERI_NONSEC_BITS: u32 = 1 << 5 | 1 << 1 | 1 << 0;
/// The registers of the RP2350 whose writes release a spinlock too.
const ALIASED: u32 = 0x180;
const ALIASED_LAST: u32 = 0x1FC;

/// The registers of the RP2040's that the model implements. The others are
/// faults.
pub(crate) const RP2040_REGISTERS: &[Modelled] = &[
    Modelled { name: "CPUID", offset: CPUID, reset: None },
    Modelled { name: "GPIO_IN", offset: GPIO_IN, reset: None },
    Modelled { name: "GPIO_HI_IN", offset: GPIO_HI_IN, reset: None },
    Modelled { name: "GPIO_OUT", offset: 0x010, reset: Some(0) },
    Modelled { name: "GPIO_OUT_SET", offset: 0x014, reset: None },
    Modelled { name: "GPIO_OUT_CLR", offset: 0x018, reset: None },
    Modelled { name: "GPIO_OUT_XOR", offset: 0x01C, reset: None },
    Modelled { name: "GPIO_OE", offset: 0x020, reset: Some(0) },
    Modelled { name: "GPIO_OE_SET", offset: 0x024, reset: None },
    Modelled { name: "GPIO_OE_CLR", offset: 0x028, reset: None },
    Modelled { name: "GPIO_OE_XOR", offset: 0x02C, reset: None },
    Modelled { name: "GPIO_HI_OUT", offset: 0x030, reset: Some(0) },
    Modelled { name: "GPIO_HI_OUT_SET", offset: 0x034, reset: None },
    Modelled { name: "GPIO_HI_OUT_CLR", offset: 0x038, reset: None },
    Modelled { name: "GPIO_HI_OUT_XOR", offset: 0x03C, reset: None },
    Modelled { name: "GPIO_HI_OE", offset: 0x040, reset: Some(0) },
    Modelled { name: "GPIO_HI_OE_SET", offset: 0x044, reset: None },
    Modelled { name: "GPIO_HI_OE_CLR", offset: 0x048, reset: None },
    Modelled { name: "GPIO_HI_OE_XOR", offset: 0x04C, reset: None },
    Modelled { name: "FIFO_ST", offset: 0x050, reset: Some(0x2) },
    Modelled { name: "FIFO_WR", offset: 0x054, reset: Some(0) },
    Modelled { name: "FIFO_RD", offset: 0x058, reset: None },
    Modelled { name: "SPINLOCK_ST", offset: SPINLOCK_ST, reset: Some(0) },
    Modelled { name: "DIV_UDIVIDEND", offset: 0x060, reset: Some(0) },
    Modelled { name: "DIV_UDIVISOR", offset: 0x064, reset: Some(0) },
    Modelled { name: "DIV_SDIVIDEND", offset: 0x068, reset: Some(0) },
    Modelled { name: "DIV_SDIVISOR", offset: 0x06c, reset: Some(0) },
    Modelled { name: "DIV_QUOTIENT", offset: 0x070, reset: Some(0) },
    Modelled { name: "DIV_REMAINDER", offset: 0x074, reset: Some(0) },
    Modelled { name: "DIV_CSR", offset: 0x078, reset: Some(1) },
    Modelled { name: "INTERP0_ACCUM0", offset: 0x080, reset: Some(0) },
    Modelled { name: "INTERP0_ACCUM1", offset: 0x084, reset: Some(0) },
    Modelled { name: "INTERP0_BASE0", offset: 0x088, reset: Some(0) },
    Modelled { name: "INTERP0_BASE1", offset: 0x08c, reset: Some(0) },
    Modelled { name: "INTERP0_BASE2", offset: 0x090, reset: Some(0) },
    Modelled { name: "INTERP0_POP_LANE0", offset: 0x094, reset: Some(0) },
    Modelled { name: "INTERP0_POP_LANE1", offset: 0x098, reset: Some(0) },
    Modelled { name: "INTERP0_POP_FULL", offset: 0x09c, reset: Some(0) },
    Modelled { name: "INTERP0_PEEK_LANE0", offset: 0x0a0, reset: Some(0) },
    Modelled { name: "INTERP0_PEEK_LANE1", offset: 0x0a4, reset: Some(0) },
    Modelled { name: "INTERP0_PEEK_FULL", offset: 0x0a8, reset: Some(0) },
    Modelled { name: "INTERP0_CTRL_LANE0", offset: 0x0ac, reset: Some(0) },
    Modelled { name: "INTERP0_CTRL_LANE1", offset: 0x0b0, reset: Some(0) },
    Modelled { name: "INTERP0_ACCUM0_ADD", offset: 0x0b4, reset: Some(0) },
    Modelled { name: "INTERP0_ACCUM1_ADD", offset: 0x0b8, reset: Some(0) },
    Modelled { name: "INTERP0_BASE_1AND0", offset: 0x0bc, reset: None },
    Modelled { name: "INTERP1_ACCUM0", offset: 0x0c0, reset: Some(0) },
    Modelled { name: "INTERP1_ACCUM1", offset: 0x0c4, reset: Some(0) },
    Modelled { name: "INTERP1_BASE0", offset: 0x0c8, reset: Some(0) },
    Modelled { name: "INTERP1_BASE1", offset: 0x0cc, reset: Some(0) },
    Modelled { name: "INTERP1_BASE2", offset: 0x0d0, reset: Some(0) },
    Modelled { name: "INTERP1_POP_LANE0", offset: 0x0d4, reset: Some(0) },
    Modelled { name: "INTERP1_POP_LANE1", offset: 0x0d8, reset: Some(0) },
    Modelled { name: "INTERP1_POP_FULL", offset: 0x0dc, reset: Some(0) },
    Modelled { name: "INTERP1_PEEK_LANE0", offset: 0x0e0, reset: Some(0) },
    Modelled { name: "INTERP1_PEEK_LANE1", offset: 0x0e4, reset: Some(0) },
    Modelled { name: "INTERP1_PEEK_FULL", offset: 0x0e8, reset: Some(0) },
    Modelled { name: "INTERP1_CTRL_LANE0", offset: 0x0ec, reset: Some(0) },
    Modelled { name: "INTERP1_CTRL_LANE1", offset: 0x0f0, reset: Some(0) },
    Modelled { name: "INTERP1_ACCUM0_ADD", offset: 0x0f4, reset: Some(0) },
    Modelled { name: "INTERP1_ACCUM1_ADD", offset: 0x0f8, reset: Some(0) },
    Modelled { name: "INTERP1_BASE_1AND0", offset: 0x0fc, reset: None },
    Modelled { name: "SPINLOCK0", offset: 0x100, reset: Some(0) },
    Modelled { name: "SPINLOCK1", offset: 0x104, reset: Some(0) },
    Modelled { name: "SPINLOCK2", offset: 0x108, reset: Some(0) },
    Modelled { name: "SPINLOCK3", offset: 0x10c, reset: Some(0) },
    Modelled { name: "SPINLOCK4", offset: 0x110, reset: Some(0) },
    Modelled { name: "SPINLOCK5", offset: 0x114, reset: Some(0) },
    Modelled { name: "SPINLOCK6", offset: 0x118, reset: Some(0) },
    Modelled { name: "SPINLOCK7", offset: 0x11c, reset: Some(0) },
    Modelled { name: "SPINLOCK8", offset: 0x120, reset: Some(0) },
    Modelled { name: "SPINLOCK9", offset: 0x124, reset: Some(0) },
    Modelled { name: "SPINLOCK10", offset: 0x128, reset: Some(0) },
    Modelled { name: "SPINLOCK11", offset: 0x12c, reset: Some(0) },
    Modelled { name: "SPINLOCK12", offset: 0x130, reset: Some(0) },
    Modelled { name: "SPINLOCK13", offset: 0x134, reset: Some(0) },
    Modelled { name: "SPINLOCK14", offset: 0x138, reset: Some(0) },
    Modelled { name: "SPINLOCK15", offset: 0x13c, reset: Some(0) },
    Modelled { name: "SPINLOCK16", offset: 0x140, reset: Some(0) },
    Modelled { name: "SPINLOCK17", offset: 0x144, reset: Some(0) },
    Modelled { name: "SPINLOCK18", offset: 0x148, reset: Some(0) },
    Modelled { name: "SPINLOCK19", offset: 0x14c, reset: Some(0) },
    Modelled { name: "SPINLOCK20", offset: 0x150, reset: Some(0) },
    Modelled { name: "SPINLOCK21", offset: 0x154, reset: Some(0) },
    Modelled { name: "SPINLOCK22", offset: 0x158, reset: Some(0) },
    Modelled { name: "SPINLOCK23", offset: 0x15c, reset: Some(0) },
    Modelled { name: "SPINLOCK24", offset: 0x160, reset: Some(0) },
    Modelled { name: "SPINLOCK25", offset: 0x164, reset: Some(0) },
    Modelled { name: "SPINLOCK26", offset: 0x168, reset: Some(0) },
    Modelled { name: "SPINLOCK27", offset: 0x16c, reset: Some(0) },
    Modelled { name: "SPINLOCK28", offset: 0x170, reset: Some(0) },
    Modelled { name: "SPINLOCK29", offset: 0x174, reset: Some(0) },
    Modelled { name: "SPINLOCK30", offset: 0x178, reset: Some(0) },
    Modelled { name: "SPINLOCK31", offset: 0x17c, reset: Some(0) },
];

/// Those of the RP2350's.
pub(crate) const RP2350_REGISTERS: &[Modelled] = &[
    Modelled { name: "CPUID", offset: CPUID, reset: None },
    Modelled { name: "GPIO_IN", offset: GPIO_IN, reset: None },
    Modelled { name: "GPIO_HI_IN", offset: GPIO_HI_IN, reset: None },
    Modelled { name: "GPIO_OUT", offset: 0x010, reset: Some(0) },
    Modelled { name: "GPIO_HI_OUT", offset: 0x014, reset: Some(0) },
    Modelled { name: "GPIO_OUT_SET", offset: 0x018, reset: None },
    Modelled { name: "GPIO_HI_OUT_SET", offset: 0x01C, reset: None },
    Modelled { name: "GPIO_OUT_CLR", offset: 0x020, reset: None },
    Modelled { name: "GPIO_HI_OUT_CLR", offset: 0x024, reset: None },
    Modelled { name: "GPIO_OUT_XOR", offset: 0x028, reset: None },
    Modelled { name: "GPIO_HI_OUT_XOR", offset: 0x02C, reset: None },
    Modelled { name: "GPIO_OE", offset: 0x030, reset: Some(0) },
    Modelled { name: "GPIO_HI_OE", offset: 0x034, reset: Some(0) },
    Modelled { name: "GPIO_OE_SET", offset: 0x038, reset: None },
    Modelled { name: "GPIO_HI_OE_SET", offset: 0x03C, reset: None },
    Modelled { name: "GPIO_OE_CLR", offset: 0x040, reset: None },
    Modelled { name: "GPIO_HI_OE_CLR", offset: 0x044, reset: None },
    Modelled { name: "GPIO_OE_XOR", offset: 0x048, reset: None },
    Modelled { name: "GPIO_HI_OE_XOR", offset: 0x04C, reset: None },
    Modelled { name: "FIFO_ST", offset: 0x050, reset: Some(0x2) },
    Modelled { name: "FIFO_WR", offset: 0x054, reset: Some(0) },
    Modelled { name: "FIFO_RD", offset: 0x058, reset: None },
    Modelled { name: "SPINLOCK_ST", offset: SPINLOCK_ST, reset: Some(0) },
    Modelled { name: "INTERP0_ACCUM0", offset: 0x080, reset: Some(0) },
    Modelled { name: "INTERP0_ACCUM1", offset: 0x084, reset: Some(0) },
    Modelled { name: "INTERP0_BASE0", offset: 0x088, reset: Some(0) },
    Modelled { name: "INTERP0_BASE1", offset: 0x08c, reset: Some(0) },
    Modelled { name: "INTERP0_BASE2", offset: 0x090, reset: Some(0) },
    Modelled { name: "INTERP0_POP_LANE0", offset: 0x094, reset: Some(0) },
    Modelled { name: "INTERP0_POP_LANE1", offset: 0x098, reset: Some(0) },
    Modelled { name: "INTERP0_POP_FULL", offset: 0x09c, reset: Some(0) },
    Modelled { name: "INTERP0_PEEK_LANE0", offset: 0x0a0, reset: Some(0) },
    Modelled { name: "INTERP0_PEEK_LANE1", offset: 0x0a4, reset: Some(0) },
    Modelled { name: "INTERP0_PEEK_FULL", offset: 0x0a8, reset: Some(0) },
    Modelled { name: "INTERP0_CTRL_LANE0", offset: 0x0ac, reset: Some(0) },
    Modelled { name: "INTERP0_CTRL_LANE1", offset: 0x0b0, reset: Some(0) },
    Modelled { name: "INTERP0_ACCUM0_ADD", offset: 0x0b4, reset: Some(0) },
    Modelled { name: "INTERP0_ACCUM1_ADD", offset: 0x0b8, reset: Some(0) },
    Modelled { name: "INTERP0_BASE_1AND0", offset: 0x0bc, reset: None },
    Modelled { name: "INTERP1_ACCUM0", offset: 0x0c0, reset: Some(0) },
    Modelled { name: "INTERP1_ACCUM1", offset: 0x0c4, reset: Some(0) },
    Modelled { name: "INTERP1_BASE0", offset: 0x0c8, reset: Some(0) },
    Modelled { name: "INTERP1_BASE1", offset: 0x0cc, reset: Some(0) },
    Modelled { name: "INTERP1_BASE2", offset: 0x0d0, reset: Some(0) },
    Modelled { name: "INTERP1_POP_LANE0", offset: 0x0d4, reset: Some(0) },
    Modelled { name: "INTERP1_POP_LANE1", offset: 0x0d8, reset: Some(0) },
    Modelled { name: "INTERP1_POP_FULL", offset: 0x0dc, reset: Some(0) },
    Modelled { name: "INTERP1_PEEK_LANE0", offset: 0x0e0, reset: Some(0) },
    Modelled { name: "INTERP1_PEEK_LANE1", offset: 0x0e4, reset: Some(0) },
    Modelled { name: "INTERP1_PEEK_FULL", offset: 0x0e8, reset: Some(0) },
    Modelled { name: "INTERP1_CTRL_LANE0", offset: 0x0ec, reset: Some(0) },
    Modelled { name: "INTERP1_CTRL_LANE1", offset: 0x0f0, reset: Some(0) },
    Modelled { name: "INTERP1_ACCUM0_ADD", offset: 0x0f4, reset: Some(0) },
    Modelled { name: "INTERP1_ACCUM1_ADD", offset: 0x0f8, reset: Some(0) },
    Modelled { name: "INTERP1_BASE_1AND0", offset: 0x0fc, reset: None },
    Modelled { name: "SPINLOCK0", offset: 0x100, reset: Some(0) },
    Modelled { name: "SPINLOCK1", offset: 0x104, reset: Some(0) },
    Modelled { name: "SPINLOCK2", offset: 0x108, reset: Some(0) },
    Modelled { name: "SPINLOCK3", offset: 0x10c, reset: Some(0) },
    Modelled { name: "SPINLOCK4", offset: 0x110, reset: Some(0) },
    Modelled { name: "SPINLOCK5", offset: 0x114, reset: Some(0) },
    Modelled { name: "SPINLOCK6", offset: 0x118, reset: Some(0) },
    Modelled { name: "SPINLOCK7", offset: 0x11c, reset: Some(0) },
    Modelled { name: "SPINLOCK8", offset: 0x120, reset: Some(0) },
    Modelled { name: "SPINLOCK9", offset: 0x124, reset: Some(0) },
    Modelled { name: "SPINLOCK10", offset: 0x128, reset: Some(0) },
    Modelled { name: "SPINLOCK11", offset: 0x12c, reset: Some(0) },
    Modelled { name: "SPINLOCK12", offset: 0x130, reset: Some(0) },
    Modelled { name: "SPINLOCK13", offset: 0x134, reset: Some(0) },
    Modelled { name: "SPINLOCK14", offset: 0x138, reset: Some(0) },
    Modelled { name: "SPINLOCK15", offset: 0x13c, reset: Some(0) },
    Modelled { name: "SPINLOCK16", offset: 0x140, reset: Some(0) },
    Modelled { name: "SPINLOCK17", offset: 0x144, reset: Some(0) },
    Modelled { name: "SPINLOCK18", offset: 0x148, reset: Some(0) },
    Modelled { name: "SPINLOCK19", offset: 0x14c, reset: Some(0) },
    Modelled { name: "SPINLOCK20", offset: 0x150, reset: Some(0) },
    Modelled { name: "SPINLOCK21", offset: 0x154, reset: Some(0) },
    Modelled { name: "SPINLOCK22", offset: 0x158, reset: Some(0) },
    Modelled { name: "SPINLOCK23", offset: 0x15c, reset: Some(0) },
    Modelled { name: "SPINLOCK24", offset: 0x160, reset: Some(0) },
    Modelled { name: "SPINLOCK25", offset: 0x164, reset: Some(0) },
    Modelled { name: "SPINLOCK26", offset: 0x168, reset: Some(0) },
    Modelled { name: "SPINLOCK27", offset: 0x16c, reset: Some(0) },
    Modelled { name: "SPINLOCK28", offset: 0x170, reset: Some(0) },
    Modelled { name: "SPINLOCK29", offset: 0x174, reset: Some(0) },
    Modelled { name: "SPINLOCK30", offset: 0x178, reset: Some(0) },
    Modelled { name: "SPINLOCK31", offset: 0x17c, reset: Some(0) },
    Modelled { name: "DOORBELL_OUT_SET", offset: 0x180, reset: Some(0) },
    Modelled { name: "DOORBELL_OUT_CLR", offset: 0x184, reset: Some(0) },
    Modelled { name: "DOORBELL_IN_SET", offset: 0x188, reset: Some(0) },
    Modelled { name: "DOORBELL_IN_CLR", offset: 0x18c, reset: Some(0) },
    Modelled { name: "PERI_NONSEC", offset: 0x190, reset: Some(0) },
    Modelled { name: "RISCV_SOFTIRQ", offset: 0x1a0, reset: Some(0) },
    Modelled { name: "MTIME_CTRL", offset: 0x1a4, reset: Some(0xD) },
    Modelled { name: "MTIME", offset: 0x1b0, reset: Some(0) },
    Modelled { name: "MTIMEH", offset: 0x1b4, reset: Some(0) },
    Modelled { name: "MTIMECMP", offset: 0x1b8, reset: Some(!0) },
    Modelled { name: "MTIMECMPH", offset: 0x1bc, reset: Some(!0) },
];

/// What differs between the SIOs of the chips.
pub(crate) struct Variant {
    /// It is the RP2350's, which has the registers from DOORBELL_OUT_SET on and
    /// no divider, and whose interpolators rotate.
    is_rp2350: bool,
    /// What the output register at an offset from GPIO_OUT is.
    output: fn(u32) -> Output,
    /// The pins of the GPIO registers, and of the GPIO_HI registers.
    pins: [&'static [Pins]; 2],
    /// The bits of the two that are a pin's, on the largest package.
    bits: [u32; 2],
    /// How many words each FIFO between the processors has room for.
    fifo_words: usize,
}

/// The RP2040's: tables 17, 19 and 20.
pub(crate) static RP2040: Variant = Variant {
    is_rp2350: false,
    // GPIO_OUT, then its aliases that set, clear and toggle bits. GPIO_OE and
    // its aliases follow in the same order, and then both again for the QSPI
    // bank.
    output: |from_out| Output {
        hi: from_out >= 0x20,
        enables: from_out & 0x10 != 0,
        change: from_out >> 2 & 3,
    },
    pins: [
        &[Pins { bank: Bank::User, first: 0, bit: 0 }],
        &[Pins { bank: Bank::Qspi, first: 0, bit: 0 }],
    ],
    bits: [0x3FFF_FFFF, 0x3F],
    // "Each FIFO is 32 bits wide, and eight entries deep."
    fifo_words: 8,
};

/// The RP2350's: tables 17 and 19 to 22 of its datasheet.
pub(crate) static RP2350: Variant = Variant {
    is_rp2350: true,
    // Each register for GPIO0 to GPIO31 is followed by that for the others.
    output: |from_out| Output {
        hi: from_out & 4 != 0,
        enables: from_out >= 0x20,
        change: from_out >> 3 & 3,
    },
    pins: [
        &[Pins { bank: Bank::User, first: 0, bit: 0 }],
        &[
            Pins { bank: Bank::User, first: 32, bit: 0 },
            // QSPI_SCK, QSPI_CSN and QSPI_SD.
            Pins { bank: Bank::Qspi, first: 0, bit: 26 },
        ],
    ],
    bits: [!0, 0xFF00_FFFF],
    // "Each FIFO is 32 bits wide and four entries deep."
    fifo_words: 4,
};

/// USB_DP and USB_DM in the RP2350's GPIO_HI registers.
const USB: u32 = 3 << 24;

/// A register of the pins' outputs.
struct Output {
    /// It is a GPIO_HI register.
    hi: bool,
    /// It has the output enables, and not the levels.
    enables: bool,
    /// What a write does: 0 replaces the bits, 1 sets those that are given, 2
    /// clears them and 3 toggles them.
    change: u32,
}

#[derive(Clone, Copy)]
enum Bank {
    User,
    Qspi,
}

/// Pins of a bank with consecutive bits in a register.
#[derive(Clone, Copy)]
struct Pins {
    bank: Bank,
    /// The first pin's place in its bank, and its bit.
    first: usize,
    bit: usize,
}

impl Pins {
    /// The bank's pads from the first pin's on, as many as fit in the register.
    fn pads(self, shared: &Shared) -> &[Pad] {
        let bank = match self.bank {
            Bank::User => &shared.bank0,
            Bank::Qspi => &shared.qspi,
        };
        let pads = bank.get(self.first..).unwrap_or(&[]);
        &pads[..pads.len().min(32 - self.bit)]
    }

    fn pads_mut(self, shared: &mut Shared) -> &mut [Pad] {
        let bank = match self.bank {
            Bank::User => &mut shared.bank0,
            Bank::Qspi => &mut shared.qspi,
        };
        bank.get_mut(self.first..).unwrap_or(&mut [])
    }
}

/// The SIO's output levels, or else its output enables, for `pins`, one bit
/// each.
fn outputs(cx: &BusCx, pins: &[Pins], enables: bool) -> u32 {
    let shared = cx.shared::<Shared>();
    pins.iter().fold(0, |value, pins| {
        pins.pads(shared).iter().enumerate().fold(value, |value, (index, pad)| {
            value | u32::from(if enables { pad.oe } else { pad.out }) << (pins.bit + index)
        })
    })
}

/// The levels of `pins`, one bit each, read by the register `by`, as they have
/// passed the input synchronisers.
///
/// The register PROC_IN_SYNC_BYPASS can "bypass the input synchronizer between
/// that GPIO and the GPIO input register in the SIO", which the datasheet
/// describes no further. That of a PIO is "a standard 2-flipflop synchroniser"
/// (section 3.5.6.3). On an RP2040 B1 a load sees what a store of GPIO_OUT did
/// to the pin from three cycles after the store, and not two, which agrees with
/// two flip-flops. The first takes the level just before the cycle that
/// precedes the read.
fn inputs(pins: &[Pins], by: &'static str, cx: &mut BusCx) -> u32 {
    let time = just_before(cx.clock, cx.cycle.saturating_sub(1));
    let mut value = 0;
    for pins in pins {
        for index in 0..pins.pads(cx.shared()).len() {
            let pad = pins.pads(cx.shared())[index];
            value |= u32::from(pad.input_at(by, time, cx)) << (pins.bit + index);
        }
    }
    value
}

/// Which interpolator the register at `offset` is in, and where in it.
fn interpolator(offset: u32) -> (usize, u32) {
    let at = offset - interpolator::FIRST;
    ((at / interpolator::SIZE) as usize, at % interpolator::SIZE)
}

/// What the SIO has for each processor.
struct Own {
    divider: Divider,
    /// INTERP0 and INTERP1.
    interpolators: [Interpolator; 2],
}

/// The chip's lines of the SIO's interrupts, each for processor 0 and 1. The
/// RP2040 has those of the FIFOs alone.
#[derive(Clone, Copy, Default)]
pub(crate) struct Lines {
    pub(crate) fifo: [u32; 2],
    pub(crate) bell: [u32; 2],
    pub(crate) timer: [u32; 2],
    /// The software interrupts of the Hazard3s.
    pub(crate) software: [u32; 2],
}

pub(crate) struct Sio {
    variant: &'static Variant,
    lines: Lines,
    /// The spinlocks that are claimed, one bit each.
    locks: u32,
    fifos: Fifos,
    /// What processors 0 and 1 have for themselves.
    own: [Own; 2],
    doorbells: Doorbells,
    platform: Platform,
    wake: Wake,
    /// How often the power-on state machine had reset the SIO when its
    /// registers were last accessed.
    resets: u32,
}

/// What the datasheet does not describe: an access while the SIO is in
/// reset. See [`crate::psm`].
fn held(cx: &BusCx) -> Result<(), Refused> {
    match cx.shared::<Shared>().sio_held {
        true => {
            Err(Refused::Unmodelled("an access while the power-on state machine holds it in reset"))
        }
        false => Ok(()),
    }
}

/// The bit of the spinlock whose register is at `offset`, or 0x80 below it.
fn lock(offset: u32) -> u32 {
    1 << (offset / 4 % 32)
}

impl Sio {
    pub(crate) fn new(variant: &'static Variant, lines: Lines) -> Sio {
        let interpolator = |_| Interpolator::new(variant.is_rp2350);
        let own = |_| Own { divider: Divider::default(), interpolators: [0, 1].map(interpolator) };
        Sio {
            variant,
            lines,
            locks: 0,
            fifos: Fifos::new(variant.fifo_words),
            own: [0, 1].map(own),
            doorbells: Doorbells::default(),
            platform: Platform::new(),
            wake: Wake::default(),
            resets: 0,
        }
    }

    /// Return to the state after reset if the power-on state machine has
    /// reset the SIO since the last access.
    fn catch_up(&mut self, cx: &BusCx) {
        // Only the RP2040's can, so the platform timer needs nothing here.
        let resets = cx.shared::<Shared>().sio_resets;
        if resets != self.resets {
            let (fifos, wake) = (self.fifos.after_reset(), std::mem::take(&mut self.wake));
            *self = Sio { resets, fifos, wake, ..Sio::new(self.variant, self.lines) };
        }
    }

    /// Release the spinlock of the register at `offset`.
    fn unlock(&mut self, offset: u32) {
        self.locks &= !lock(offset);
    }

    /// "The SIO address decoder detects writes to spinlocks by decoding on bit
    /// 8 of the address" (erratum RP2350-E2).
    fn unlock_aliased(&mut self, offset: u32, cx: &mut BusCx) {
        if self.locks & lock(offset) != 0 {
            let by = "RP2350-E2, a write to a register of the SIO that released a spinlock";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.unlock(offset);
    }

    /// Take a write of `value` to the output register at `offset`.
    fn output(&self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let Output { hi, enables, change } = (self.variant.output)(offset - GPIO_OUT);
        let (pins, bits) = (self.variant.pins[usize::from(hi)], self.variant.bits[usize::from(hi)]);
        let old = outputs(cx, pins, enables);
        // The register, and "an atomic bit-set", "bit-clear" and "bitwise XOR"
        // on it (tables 22 to 24).
        let new = match change {
            0 => value,
            1 => old | value,
            2 => old & !value,
            _ => old ^ value,
        };
        // The other bits are reserved.
        let new = new & bits;
        let present = pins.iter().fold(0, |present, pins| {
            let count = pins.pads(cx.shared()).len() as u32;
            let above = u32::MAX.checked_shl(count).unwrap_or(0);
            present | !above << pins.bit
        });
        match new & !present {
            0 => {}
            absent if hi && absent & USB != 0 => {
                return Err(Refused::Unmodelled("the USB controller's DP or DM as a GPIO"));
            }
            _ => return Err(Refused::Unmodelled("a pin that the chip's package does not have")),
        }
        for pins in pins {
            for index in 0..pins.pads(cx.shared()).len() {
                let bit = pins.bit + index;
                if (old ^ new) >> bit & 1 == 0 {
                    continue;
                }
                let pad = &mut pins.pads_mut(cx.shared_mut())[index];
                let level = new >> bit & 1 != 0;
                *(if enables { &mut pad.oe } else { &mut pad.out }) = level;
                let pad = *pad;
                pad.settle(cx);
            }
        }
        Ok(())
    }
}

impl Block for Sio {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        held(cx)?;
        self.catch_up(cx);
        let Variant { is_rp2350, output, pins, .. } = *self.variant;
        match offset {
            // "Value is 0 when read from processor core 0, and 1 when read
            // from processor core 1" (table 18).
            CPUID => Ok(cx.core() as u32),
            // "Input value for GPIO0...29" (table 19).
            GPIO_IN => Ok(inputs(pins[0], "the SIO's GPIO_IN", cx)),
            // "Input value on QSPI IO in order 0..5: SCLK, SSn, SD0, SD1,
            // SD2, SD3" (table 20).
            GPIO_HI_IN => Ok(inputs(pins[1], "the SIO's GPIO_HI_IN", cx)),
            GPIO_OUT..=GPIO_HI_OE_XOR => match output(offset - GPIO_OUT) {
                // "Reading back gives the last value written, NOT the input
                // value from the pins" (tables 21 and 29), and likewise
                // tables 25 and 33.
                Output { hi, enables, change: 0 } => {
                    Ok(outputs(cx, pins[usize::from(hi)], enables))
                }
                // Write-only in tables 22 to 24, 26 to 28, 30 to 32 and 34 to
                // 36, which do not say what a read returns.
                _ => Err(Refused::Unmodelled("a read of a write-only register")),
            },
            // "A bitmap containing the state of all 32 spinlocks
            // (1=locked)" (table 40).
            SPINLOCK_ST => Ok(self.locks),
            // "Return 0 if lock is already locked", "Otherwise return
            // nonzero, and simultaneously claim the lock", and "The value
            // returned on success is 0x1 << lock number" (table 80).
            SPINLOCK0..=SPINLOCK31 => {
                let lock = lock(offset);
                let free = self.locks & lock == 0;
                self.locks |= lock;
                Ok(if free { lock } else { 0 })
            }
            fifo::FIRST..=fifo::LAST => self.fifos.read(offset, cx),
            divider::FIRST..=divider::LAST if !is_rp2350 => {
                self.own[cx.core()].divider.read(offset, cx)
            }
            interpolator::FIRST..=interpolator::LAST => {
                let (number, register) = interpolator(offset);
                self.own[cx.core()].interpolators[number].read(register)
            }
            doorbell::FIRST..=doorbell::LAST if is_rp2350 => self.doorbells.read(offset, cx),
            PERI_NONSEC if is_rp2350 => Ok(0),
            platform::FIRST..=platform::LAST if is_rp2350 => self.platform.read(offset, cx),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        held(cx)?;
        self.catch_up(cx);
        let is_rp2350 = self.variant.is_rp2350;
        if is_rp2350 && (ALIASED..=ALIASED_LAST).contains(&offset) {
            self.unlock_aliased(offset, cx);
        }
        match offset {
            // Read-only in table 18, which does not say what a write does.
            CPUID => Err(Refused::Unmodelled("a write to the read-only CPUID")),
            // Read-only in tables 19 and 20, likewise.
            GPIO_IN => Err(Refused::Unmodelled("a write to the read-only GPIO_IN")),
            GPIO_HI_IN => Err(Refused::Unmodelled("a write to the read-only GPIO_HI_IN")),
            // Read-only in table 40, likewise.
            SPINLOCK_ST => Err(Refused::Unmodelled("a write to the read-only SPINLOCK_ST")),
            // "Writing (any value) releases the lock" (table 80).
            SPINLOCK0..=SPINLOCK31 => {
                self.unlock(offset);
                Ok(())
            }
            fifo::FIRST..=fifo::LAST => self.fifos.write(offset, value, cx),
            divider::FIRST..=divider::LAST if !is_rp2350 => {
                self.own[cx.core()].divider.write(offset, value, cx)
            }
            interpolator::FIRST..=interpolator::LAST => {
                let (number, register) = interpolator(offset);
                self.own[cx.core()].interpolators[number].write(number, register, value)
            }
            GPIO_OUT..=GPIO_HI_OE_XOR => self.output(offset, value, cx),
            doorbell::FIRST..=doorbell::LAST if is_rp2350 => {
                self.doorbells.write(offset, value, cx)
            }
            PERI_NONSEC if is_rp2350 => match value & PERI_NONSEC_BITS {
                0 => Ok(()),
                _ => Err(Refused::Unmodelled("a peripheral of the Non-secure SIO")),
            },
            platform::FIRST..=platform::LAST if is_rp2350 => self.platform.write(offset, value, cx),
            _ => Err(Refused::NoModel),
        }
    }

    /// The power-on state machine's reset of the SIO ends the interrupts at
    /// once, without an access.
    fn poll(&mut self, cx: &mut BusCx) {
        self.catch_up(cx);
        if self.variant.is_rp2350 {
            self.platform.poll(&mut self.wake, cx);
        }
    }

    fn waker_set(&mut self, waker: Waker) {
        self.wake.waker_set(waker);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let Lines { fifo, bell, timer, software } = self.lines;
        let on = |lines: [u32; 2], cores: u32| {
            u64::from(cores & 1) << lines[0] | u64::from(cores >> 1 & 1) << lines[1]
        };
        let fifos = on(fifo, self.fifos.requested(cycle));
        if !self.variant.is_rp2350 {
            return fifos;
        }
        fifos
            | on(bell, self.doorbells.requested(cycle))
            | on(timer, self.platform.timer_requested(cycle))
            | on(software, self.platform.software_requested(cycle))
    }

    /// RESETS has no reset for the SIO. A reset of the chip releases the
    /// spinlocks, empties the FIFOs and resets the dividers and the
    /// interpolators, and the rest that the RP2350 has.
    fn reset(&mut self) {}

    fn chip_reset(&mut self, _: Reset, _: &mut BusCx) {
        let mut wake = std::mem::take(&mut self.wake);
        wake.chip_reset();
        *self = Sio { resets: self.resets, wake, ..Sio::new(self.variant, self.lines) };
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_asm::thumb_asm;
    use microsim_core::peripheral::Size;
    use microsim_core::{ComponentFault, PeripheralFault};

    use crate::tests::{both_running, chip_running, code, in_u1, release};

    const SIO: u32 = 0xD000_0000;

    fn chip() -> Standalone {
        crate::tests::chip()
    }

    /// CPUID reads the number of the processor that reads it.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 18: CPUID, at offset 0 (table
    /// 17), "is 0 when read from processor core 0, and 1 when read from
    /// processor core 1".
    #[test]
    fn cpuid_reads_the_number_of_the_core() {
        let mut chip = both_running(&code(thumb_asm!(
            "
                ldr r0, =0xD0000000
                ldr r1, [r0]
                b .
            "
        )));
        chip.cpu.r[1] = 7;
        chip.run(20).unwrap();
        assert_eq!([0, 1].map(|core| chip.core(core).r[1]), [0, 1]);
    }

    /// Of two processors that claim a spinlock in the same cycle, core 0 gets
    /// it.
    ///
    /// Section 2.3.1.3: "If both cores try to claim the same lock on the same
    /// clock cycle, core 0 succeeds."
    #[test]
    fn core_0_gets_a_spinlock_that_both_claim_at_once() {
        let mut chip = both_running(&code(thumb_asm!(
            "
                ldr r0, =0xD0000100
                ldr r1, [r0]
                b .
            "
        )));
        chip.run(20).unwrap();
        assert_eq!([0, 1].map(|core| chip.core(core).r[1]), [1, 0]);
    }

    /// Both processors' writes to the pins in one cycle take effect, core 0's
    /// first.
    ///
    /// Section 2.3.1.2: "If both processors write to an OUT or OE register (or
    /// any of its SET/CLR/XOR aliases) on the same clock cycle, the result is
    /// as though core 0 wrote first, and core 1 wrote immediately afterward.
    /// For example, if core 0 SETs a bit, and core 1 simultaneously XORs it,
    /// the bit will be set to 0".
    #[test]
    fn writes_to_the_pins_in_one_cycle_apply_core_0s_first() {
        // Core 0 sets 0b0011, and core 1 toggles 0b0110.
        let mut chip = both_running(&code(thumb_asm!(
            "
                ldr r0, =0xD0000000
                ldr r1, [r0]
                adr r2, 1f
                lsls r1, r1, #3
                adds r2, r2, r1
                ldm r2!, {r3, r4}
                adds r0, r0, r3
                str r4, [r0]
                b .
                .balign 4
            1:  .word 0x14, 0b0011, 0x1C, 0b0110
            "
        )));
        chip.run(40).unwrap();
        assert_eq!(chip.read(SIO + 0x10, Size::Word), Ok(0b0101));
    }

    /// Each processor has a divider and interpolators of its own.
    ///
    /// Section 2.3.1.5: "The SIO provides one 8-cycle signed/unsigned
    /// divide/modulo module to each of the cores", and section 2.3.1.6: "Each
    /// core is equipped with two interpolators".
    #[test]
    fn each_core_has_a_divider_and_interpolators_of_its_own() {
        // Each divides 100 by 7 plus its number and sets BASE0 of INTERP1.
        let mut chip = both_running(&code(thumb_asm!(
            "
                ldr r0, =0xD0000000
                ldr r1, [r0]
                adds r1, r1, #7
                movs r2, #100
                str r2, [r0, #0x60]
                str r1, [r0, #0x64]
                movs r3, #0xC8
                str r1, [r0, r3]
                movs r2, #20
            1:  subs r2, r2, #1
                bne 1b
                ldr r4, [r0, #0x70]
                ldr r5, [r0, #0x74]
                ldr r6, [r0, r3]
                b .
            "
        )));
        chip.run(150).unwrap();
        let results = [0, 1].map(|core| chip.core(core).r[4..7].to_vec());
        assert_eq!(results, [[14, 2, 7], [12, 4, 8]]);
    }

    /// A write to CPUID faults as not modelled.
    ///
    /// Table 18 has CPUID as read-only and does not say what a write does.
    #[test]
    fn a_write_to_cpuid_is_not_modelled() {
        assert_eq!(
            chip().write(SIO, Size::Word, 1),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "SIO".into(),
                fault: PeripheralFault::Unmodelled { what: "a write to the read-only CPUID" }
            }))
        );
    }

    /// A load or store of the SIO takes one cycle, and one of the SRAM two.
    ///
    /// Section 2.3.1: "All IOPORT reads and writes (and therefore all SIO
    /// accesses) take place in exactly one cycle, unlike the main AHB-Lite
    /// system bus, where the Cortex-M0+ requires two cycles for a load or
    /// store".
    #[test]
    fn an_access_to_the_sio_takes_one_cycle() {
        let mut chip = chip_running(&code(thumb_asm!(
            "
                ldr r0, [r1]
                str r0, [r1, #0x14]
                ldr r0, [r2]
                str r0, [r2]
                b .
            "
        )));
        (chip.cpu.r[1], chip.cpu.r[2]) = (SIO, 0x2000_0000);
        let cycles = [(); 4].map(|()| {
            let before = chip.cycles();
            chip.step().unwrap();
            chip.cycles() - before
        });
        assert_eq!(cycles, [1, 1, 2, 2]);
    }

    /// GPIO_IN has the level of a pin two cycles after the pin.
    ///
    /// Measured on an RP2040 B1: a load of GPIO_IN 1 to 6 cycles after a store
    /// of GPIO_OUT read 0, 0, 1, 1, 1 and 1.
    #[test]
    fn a_load_sees_what_a_store_did_to_a_pin_three_cycles_after_it() {
        let seen = [1, 2, 3, 4, 5, 6].map(|after| {
            let mut program = code(thumb_asm!("str r0, [r1, #0x14]"));
            for _ in 1..after {
                program.extend(code(thumb_asm!("nop")));
            }
            program.extend(code(thumb_asm!("ldr r0, [r1, #0x04]")));
            let mut chip = chip_running(&program);
            release(&mut chip, "IO_BANK0");
            release(&mut chip, "PADS_BANK0");
            chip.write(0x4001_4004, Size::Word, 5).unwrap();
            chip.write(SIO + 0x24, Size::Word, 1).unwrap();
            (chip.cpu.r[0], chip.cpu.r[1]) = (1, SIO);
            for _ in 0..=after {
                chip.step().unwrap();
            }
            chip.cpu.r[0]
        });
        assert_eq!(seen, [0, 0, 1, 1, 1, 1]);
    }

    /// A spinlock is claimed by a read, which returns its bit, and released by
    /// a write.
    ///
    /// Section 2.3.1.3: "Read: attempt to claim the lock. Read value is nonzero
    /// if the lock was successfully claimed, or zero if the lock had already
    /// been claimed by a previous read", and "Write (any value): release the
    /// lock". Table 80: "The value returned on success is 0x1 << lock number".
    /// Table 40: SPINLOCK_ST is "A bitmap containing the state of all 32
    /// spinlocks (1=locked)". Table 17 has SPINLOCK_ST at 0x05c and the
    /// spinlocks at 0x100 to 0x17c.
    #[test]
    fn a_spinlock_is_claimed_by_a_read_and_released_by_a_write() {
        let mut chip = chip();
        let (first, last, state) = (SIO + 0x100, SIO + 0x17C, SIO + 0x05C);
        assert_eq!(chip.read(state, Size::Word), Ok(0));
        assert_eq!(chip.read(last, Size::Word), Ok(1 << 31));
        assert_eq!(chip.read(last, Size::Word), Ok(0));
        assert_eq!(chip.read(first, Size::Word), Ok(1));
        assert_eq!(chip.read(state, Size::Word), Ok(1 << 31 | 1));
        chip.write(last, Size::Word, 0).unwrap();
        assert_eq!(chip.read(state, Size::Word), Ok(1));
        assert_eq!(chip.read(last, Size::Word), Ok(1 << 31));
        assert_eq!(chip.read(first, Size::Word), Ok(0));
    }

    /// A write to SPINLOCK_ST faults as not modelled.
    ///
    /// Table 40 has SPINLOCK_ST as read-only and does not say what a write
    /// does.
    #[test]
    fn a_write_to_the_state_of_the_spinlocks_is_not_modelled() {
        let what = "a write to the read-only SPINLOCK_ST";
        assert_eq!(
            chip().write(SIO + 0x05C, Size::Word, 0),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "SIO".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
    }

    /// A reset of the chip releases the spinlocks.
    ///
    /// Tables 40 and 80: SPINLOCK_ST and the spinlocks reset to 0x00000000, so
    /// all are free.
    #[test]
    fn a_reset_of_the_chip_releases_the_spinlocks() {
        let mut chip = chip();
        assert_eq!(chip.read(SIO + 0x104, Size::Word), Ok(2));
        chip.reset(microsim_core::peripheral::Reset::External).unwrap();
        assert_eq!(chip.read(SIO + 0x05C, Size::Word), Ok(0));
    }
}

/// GPIO_HI_IN, at the pins.
#[cfg(all(test, feature = "rp2040"))]
mod pin_tests {
    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_core::chip::BuildError;
    use microsim_core::peripheral::Size;
    use microsim_core::sim::net::{Drive, DriverId, Electrical};
    use microsim_core::sim::{Sim, Time};
    use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};

    use crate::rp2040::{self};
    use crate::tests::{config, in_u1, release, rom};

    const GPIO_IN: u32 = 0xD000_0004;
    const GPIO_HI_IN: u32 = 0xD000_0008;
    const PADS_QSPI: u32 = 0x4002_0000;

    /// A chip with a part of the board on its pin `name`.
    fn wired(name: &str) -> (Standalone, DriverId) {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let wire = sim.net_add("WIRE");
        let other =
            sim.component_build("bench", None).on(rails).driver_add(wire, Electrical::PLACEHOLDER);
        let id = Mcu::builder("U1", config(&rom()))
            .pad(name, wire)
            .rails(rails)
            .build(&mut sim)
            .unwrap();
        (Standalone { sim, id, rails }, other)
    }

    fn drive(chip: &mut Standalone, driver: DriverId, drive: Drive) {
        let now = chip.sim.now();
        chip.driver_schedule(driver, drive, now + Time::from_us(1));
        chip.sim.advance_to(now + Time::from_us(2)).unwrap();
    }

    /// With nothing connected, GPIO_HI_IN reads only the chip select high.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 20: "Input value on QSPI IO in
    /// order 0..5: SCLK, SSn, SD0, SD1, SD2, SD3". After reset SS is pulled up
    /// and SCLK down (tables 351 and 356). The pins that float read as 0: with
    /// nothing connected, nothing on the board can tell.
    #[test]
    fn with_nothing_connected_only_the_chip_select_reads_high() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(GPIO_HI_IN, Size::Word), Ok(0b00_0010));
        assert_eq!(chip.sim.findings(), []);
    }

    /// Each pin of the QSPI bank reads in its own bit of GPIO_HI_IN.
    ///
    /// Table 20, bit by bit. The boot ROM reads the chip select pin this way,
    /// section 2.8.1: "Check if SPI CS pin is tied low".
    #[test]
    fn each_pin_reads_in_its_bit() {
        for (bit, name) in rp2040::PINS.into_iter().enumerate() {
            let (mut chip, other) = wired(name);
            drive(&mut chip, other, Drive::High);
            assert_eq!(chip.read(GPIO_HI_IN, Size::Word), Ok(0b00_0010 | 1 << bit), "{name}");
            drive(&mut chip, other, Drive::Low);
            assert_eq!(chip.read(GPIO_HI_IN, Size::Word), Ok(0b00_0010 & !(1 << bit)), "{name}");
        }
    }

    /// With nothing connected, GPIO_IN reads 0, as every pad pulls its pin
    /// down.
    ///
    /// Table 19: bits 29 to 0 are the "Input value for GPIO0...29". Table 346:
    /// PDE resets to 1.
    #[test]
    fn with_nothing_connected_every_pin_of_the_user_bank_reads_low() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(GPIO_IN, Size::Word), Ok(0));
        assert_eq!(chip.sim.findings(), []);
    }

    /// Each pin of the user bank reads in its own bit of GPIO_IN, whatever its
    /// function.
    ///
    /// Table 19, bit by bit. Table 283: "the input is always connected, so
    /// software can check the state of GPIOs at any time".
    #[test]
    fn each_pin_of_the_user_bank_reads_in_its_bit() {
        for (bit, name) in rp2040::GPIOS.into_iter().enumerate() {
            let (mut chip, other) = wired(name);
            drive(&mut chip, other, Drive::High);
            assert_eq!(chip.read(GPIO_IN, Size::Word), Ok(1 << bit), "{name}");
            drive(&mut chip, other, Drive::Low);
            assert_eq!(chip.read(GPIO_IN, Size::Word), Ok(0), "{name}");
        }
    }

    /// Reading a floating pin that something is connected to is a finding.
    ///
    /// A floating input is noise on hardware. SD0 has no pull after reset
    /// (table 352).
    #[test]
    fn reading_a_floating_pin_that_something_is_connected_to_is_a_finding() {
        let (mut chip, _) = wired("QSPI_SD0");
        assert_eq!(
            chip.read(GPIO_HI_IN, Size::Word),
            Err(Fault::Component {
                component: Component { reference: "U1".into(), value: Some("RP2040".into()) },
                fault: ComponentFault::Finding {
                    kind: FindingKind::FloatingInput,
                    net: Some("WIRE".into()),
                    time: Time::ZERO,
                    by: "the SIO's GPIO_HI_IN",
                },
            })
        );
    }

    /// A pin whose pad has its input disabled reads as 0, whatever it carries.
    ///
    /// Tables 351 to 356: IE, bit 6, is "Input enable". What the SIO reads of a
    /// pad without it, the datasheet does not say. It is as on an RP2040 B1.
    #[test]
    fn a_pin_whose_input_is_disabled_reads_as_0() {
        let mut chip = crate::tests::chip();
        release(&mut chip, "PADS_QSPI");
        // SD3 is pulled up, and bit 5.
        let (sd3, settle) = (PADS_QSPI + 0x14, Time::from_us(1));
        for (control, level) in [(0x5A, 1), (0x1A, 0), (0x5A, 1)] {
            chip.write(sd3, Size::Word, control).unwrap();
            let at = chip.now() + settle;
            chip.advance_to(at).unwrap();
            assert_eq!(chip.read(GPIO_HI_IN, Size::Word).unwrap() >> 5 & 1, level, "{control:#x}");
        }
    }

    /// A write to GPIO_HI_IN faults as not modelled.
    ///
    /// Table 20: GPIO_HI_IN is read-only.
    #[test]
    fn a_write_to_the_input_register_is_not_modelled() {
        let mut chip = crate::tests::chip();
        let what = "a write to the read-only GPIO_HI_IN";
        assert_eq!(
            chip.write(GPIO_HI_IN, Size::Word, 0),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "SIO".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
    }

    /// GPIO_OUT and GPIO_OE hold bits 29 to 0 and have aliases that set, clear
    /// and toggle them.
    ///
    /// Tables 21 to 28: GPIO_OUT and GPIO_OE have bits 29 to 0, read back "the
    /// last value written", and each has aliases at the next three registers
    /// for "an atomic bit-set", "bit-clear" and "bitwise XOR". Table 17 has
    /// GPIO_OUT at 0x010 and GPIO_OE at 0x020.
    #[test]
    fn the_user_banks_output_registers_have_aliases_that_set_clear_and_toggle_bits() {
        let mut chip = crate::tests::chip();
        for register in [0xD000_0010, 0xD000_0020] {
            chip.write(register, Size::Word, 0xE000_0005).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0x2000_0005));
            chip.write(register + 4, Size::Word, 0x0200_0010).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0x2200_0015), "set");
            chip.write(register + 8, Size::Word, 0x2000_0006).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0x0200_0011), "clear");
            chip.write(register + 12, Size::Word, 0xC200_0030).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0x0000_0021), "toggle");
        }
        // The registers are apart, and so are the banks.
        chip.write(0xD000_0010, Size::Word, 0).unwrap();
        assert_eq!(chip.read(0xD000_0020, Size::Word), Ok(0x0000_0021));
        assert_eq!(chip.read(0xD000_0040, Size::Word), Ok(0));
    }

    /// GPIO_HI_OUT and GPIO_HI_OE hold bits 5 to 0 and have aliases that set,
    /// clear and toggle them.
    ///
    /// Tables 29 to 36: GPIO_HI_OUT and GPIO_HI_OE have bits 5 to 0, read back
    /// "the last value written", and each has aliases at the next three
    /// registers for "an atomic bit-set", "bit-clear" and "bitwise XOR". Table
    /// 17 has GPIO_HI_OUT at 0x030 and GPIO_HI_OE at 0x040.
    #[test]
    fn the_output_registers_have_aliases_that_set_clear_and_toggle_bits() {
        let mut chip = crate::tests::chip();
        for register in [0xD000_0030, 0xD000_0040] {
            chip.write(register, Size::Word, 0xFFFF_FFC5).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0b00_0101));
            chip.write(register + 4, Size::Word, 0b01_0001).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0b01_0101), "set");
            chip.write(register + 8, Size::Word, 0b00_0110).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0b01_0001), "clear");
            chip.write(register + 12, Size::Word, 0b11_0000).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0b10_0001), "toggle");
        }
        // The two registers are apart.
        chip.write(0xD000_0030, Size::Word, 0).unwrap();
        assert_eq!(chip.read(0xD000_0040, Size::Word), Ok(0b10_0001));
    }

    /// A read of an alias of an output or output enable register faults as not
    /// modelled.
    ///
    /// Tables 22 to 24, 26 to 28, 30 to 32 and 34 to 36: the aliases are
    /// write-only. What a read returns, the datasheet does not say.
    #[test]
    fn a_read_of_an_alias_of_an_output_register_is_not_modelled() {
        let mut chip = crate::tests::chip();
        let what = "a read of a write-only register";
        for alias in [0x14, 0x18, 0x1C, 0x24, 0x28, 0x2C, 0x34, 0x38, 0x3C, 0x44, 0x48, 0x4C] {
            assert_eq!(
                chip.read(0xD000_0000 + alias, Size::Word),
                Err(in_u1(ComponentFault::Peripheral {
                    peripheral: "SIO".into(),
                    fault: PeripheralFault::Unmodelled { what }
                })),
                "{alias:#x}"
            );
        }
    }

    /// Building the chip fails for a board that wires a pin the chip lacks, and
    /// the error lists the pins it has.
    #[test]
    fn a_board_cannot_wire_a_pad_the_chip_lacks() {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let wire = sim.net_add("WIRE");
        let chip = Mcu::builder("U1", config(&rom())).pad("QSPI_SD4", wire);
        let Err(BuildError::NoSuchPad(error)) = chip.rails(rails).build(&mut sim) else {
            panic!("the chip was built");
        };
        assert_eq!((&error.chip[..], &error.pad[..]), ("RP2040", "QSPI_SD4"));
        assert_eq!(error.pads.len(), 44);
        assert_eq!(error.pads[..6], rp2040::PINS);
        assert_eq!(error.pads[6..36], rp2040::GPIOS);
        let others = ["RUN", "TESTEN", "SWCLK", "SWD", "USB_DP", "USB_DM", "XIN", "XOUT"];
        assert_eq!(error.pads[36..], others);
    }
}
