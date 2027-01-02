//! What the clocks block has on each chip: the RP2040 datasheet's section
//! 2.15.7 and the RP2350 datasheet's section 8.1.7.

use super::outputs::DC50;
use super::{AUXSRC, ENABLE, KILL, NUDGE, PHASE, Source, gates};
use crate::bus::Modelled;

/// The clocks block of a chip.
pub(crate) struct Variant {
    /// The registers that the model implements. The others are faults.
    pub(crate) registers: &'static [Modelled],
    /// `clk_peri`, `clk_usb`, `clk_adc`, the RP2040's `clk_rtc` or the RP2350's
    /// `clk_hstx`, and from [`OUTPUTS`](super::OUTPUTS) on `clk_gpout0` to
    /// `clk_gpout3`.
    pub(super) generators: [Generator; 8],
    /// The auxiliary sources of `clk_ref`, by their numbers in AUXSRC.
    pub(super) ref_sources: &'static [Source],
    /// What an SRC of 3 selects for `clk_ref`, if that is a source.
    pub(super) ref_src_3: Option<Source>,
    /// INT of CLK_REF_DIV.
    pub(super) ref_int: u32,
    /// The highest `clk_ref`, in hertz, if the datasheet gives one.
    pub(super) ref_max_hz: Option<u64>,
    /// The auxiliary sources of `clk_sys`, by their numbers in AUXSRC.
    pub(super) sys_sources: &'static [Source],
    /// The highest `clk_sys`, in hertz, and the fault of a higher one.
    pub(super) sys_max: (u64, &'static str),
    /// The bit of a divider's register that its INT starts at. FRAC is below.
    pub(super) int_at: u32,
    /// What an INT of 0 divides by, if not by one more than the highest INT.
    pub(super) int_0: Option<u64>,
    /// ENABLED in the CTRL of a generator, if it has that.
    pub(super) enabled: u32,
    /// The offsets of CLK_SYS_RESUS_CTRL, which CLK_SYS_RESUS_STATUS follows,
    /// of WAKE_EN0, which WAKE_EN1, SLEEP_EN0, SLEEP_EN1, ENABLED0 and ENABLED1
    /// follow, and of INTR, which INTE, INTF and
    /// INTS follow.
    pub(super) resus_ctrl: u32,
    pub(super) wake_en0: u32,
    pub(super) intr: u32,
    /// The offset of FC0_REF_KHZ, which the frequency counter's other registers
    /// follow.
    pub(super) counter: u32,
    /// What the frequency counter can count, from an SRC of 1 on.
    pub(super) counted: &'static [Source],
    /// The gates of its clocks.
    pub(super) gates: &'static gates::Layout,
    /// The tick generators run on over a reset by the watchdog. The RP2040's
    /// is in the watchdog.
    pub(super) tick_outlasts_watchdog: bool,
    /// So do the dividers of `clk_ref` and `clk_sys`. On the RP2350 `clk_ref`
    /// starts "with no divider" again (section 7.4.1).
    pub(super) dividers_outlast_watchdog: bool,
}

/// A generator of a clock for peripherals or for a pin. It has an auxiliary
/// source and an enable, and no glitchless multiplexer.
pub(super) struct Generator {
    /// The offset of its CTRL. DIV is 4 after it, if it has one, and
    /// SELECTED 8.
    pub(super) ctrl: u32,
    /// The bits of its CTRL and of its DIV that can be written.
    pub(super) ctrl_bits: u32,
    pub(super) div_bits: u32,
    /// Its sources, by their numbers in AUXSRC.
    pub(super) sources: &'static [Source],
}

impl Variant {
    /// What a divider with `div` in its register divides by, if `bits` of that
    /// can be written.
    pub(super) fn divisor(&self, div: u32, bits: u32) -> u64 {
        match (div & bits) >> self.int_at {
            0 => self.int_0.unwrap_or(u64::from(bits >> self.int_at) + 1),
            int => int.into(),
        }
    }

    /// The bits of FRAC in a divider's register.
    pub(super) fn frac(&self) -> u32 {
        (1 << self.int_at) - 1
    }

    /// The generator that has a register at `offset`, and which of its
    /// registers that is: 0 for CTRL, 4 for DIV and 8 for SELECTED.
    pub(super) fn generator(&self, offset: u32) -> Option<(usize, u32)> {
        let index = self.generators.iter().position(|generator| {
            offset.checked_sub(generator.ctrl).is_some_and(|register| register < 12)
        })?;
        let register = offset - self.generators[index].ctrl;
        (register != 4 || self.generators[index].div_bits != 0).then_some((index, register))
    }
}

/// The bits of CTRL that a generator with a phase can have written.
const WITH_PHASE: u32 = NUDGE | PHASE | ENABLE | KILL | AUXSRC;

/// The RP2040's: tables 209 to 249.
///
/// `clk_peri` has no divider. Those of `clk_usb` and `clk_adc` have an
/// INT of two bits (tables 230 and 233).
pub(crate) static RP2040: Variant = {
    use Source::*;
    const OTHERS: &[Source] = &[PllUsb, PllSys, Rosc, Xosc, Pin(0), Pin(1)];
    // Tables 209, 212, 215 and 218. The last two have the ring oscillator's
    // phase-shifted output.
    const FOR_PINS: &[Source] =
        &[PllSys, Pin(0), Pin(1), PllUsb, Rosc, Xosc, Sys, Clock(1), Clock(2), Clock(3), Ref];
    const fn output(ctrl: u32) -> Generator {
        let ctrl_bits = WITH_PHASE | DC50;
        Generator { ctrl, ctrl_bits, div_bits: 0xFFFF_FFFF, sources: FOR_PINS }
    }
    const fn other(ctrl: u32, div_bits: u32) -> Generator {
        Generator { ctrl, ctrl_bits: WITH_PHASE, div_bits, sources: OTHERS }
    }
    Variant {
        registers: RP2040_REGISTERS,
        generators: [
            Generator {
                ctrl: 0x048,
                ctrl_bits: ENABLE | KILL | AUXSRC,
                div_bits: 0,
                sources: &[Sys, PllSys, PllUsb, Rosc, Xosc, Pin(0), Pin(1)],
            },
            other(0x054, 3 << 8),
            other(0x060, 3 << 8),
            other(0x06C, 0xFFFF_FFFF),
            output(0x000),
            output(0x00C),
            output(0x018),
            output(0x024),
        ],
        ref_sources: &[PllUsb, Pin(0), Pin(1)],
        ref_src_3: None,
        ref_int: 3 << 8,
        ref_max_hz: None,
        sys_sources: &[PllSys, PllUsb, Rosc, Xosc, Pin(0), Pin(1)],
        // The clock generators have "maximum frequencies", and "For the system
        // PLL this is 133 MHz" (section 2.18.2).
        sys_max: (133_000_000, "a clk_sys of more than 133 MHz"),
        int_at: 8,
        // "0 -> divide by 2^16" (table 225).
        int_0: Some(1 << 16),
        enabled: 0,
        resus_ctrl: 0x078,
        wake_en0: 0x0A0,
        intr: 0x0B8,
        counter: 0x080,
        // Table 245. The fourth is the ring oscillator's phase-shifted output.
        counted: &[
            PllSys,
            PllUsb,
            Rosc,
            Rosc,
            Xosc,
            Pin(0),
            Pin(1),
            Ref,
            Sys,
            Clock(0),
            Clock(1),
            Clock(2),
            Clock(3),
        ],
        gates: &gates::RP2040,
        tick_outlasts_watchdog: true,
        dividers_outlast_watchdog: true,
    }
};

const RP2040_REGISTERS: &[Modelled] = &[
    Modelled { name: "CLK_GPOUT0_CTRL", offset: 0x000, reset: Some(0) },
    Modelled { name: "CLK_GPOUT0_DIV", offset: 0x004, reset: Some(1 << 8) },
    Modelled { name: "CLK_GPOUT0_SELECTED", offset: 0x008, reset: Some(1) },
    Modelled { name: "CLK_GPOUT1_CTRL", offset: 0x00C, reset: Some(0) },
    Modelled { name: "CLK_GPOUT1_DIV", offset: 0x010, reset: Some(1 << 8) },
    Modelled { name: "CLK_GPOUT1_SELECTED", offset: 0x014, reset: Some(1) },
    Modelled { name: "CLK_GPOUT2_CTRL", offset: 0x018, reset: Some(0) },
    Modelled { name: "CLK_GPOUT2_DIV", offset: 0x01C, reset: Some(1 << 8) },
    Modelled { name: "CLK_GPOUT2_SELECTED", offset: 0x020, reset: Some(1) },
    Modelled { name: "CLK_GPOUT3_CTRL", offset: 0x024, reset: Some(0) },
    Modelled { name: "CLK_GPOUT3_DIV", offset: 0x028, reset: Some(1 << 8) },
    Modelled { name: "CLK_GPOUT3_SELECTED", offset: 0x02C, reset: Some(1) },
    Modelled { name: "CLK_REF_CTRL", offset: 0x030, reset: Some(0) },
    Modelled { name: "CLK_REF_DIV", offset: 0x034, reset: Some(1 << 8) },
    Modelled { name: "CLK_REF_SELECTED", offset: 0x038, reset: Some(1) },
    Modelled { name: "CLK_SYS_CTRL", offset: 0x03C, reset: Some(0) },
    Modelled { name: "CLK_SYS_DIV", offset: 0x040, reset: Some(1 << 8) },
    Modelled { name: "CLK_SYS_SELECTED", offset: 0x044, reset: Some(1) },
    Modelled { name: "CLK_PERI_CTRL", offset: 0x048, reset: Some(0) },
    Modelled { name: "CLK_PERI_SELECTED", offset: 0x050, reset: Some(1) },
    Modelled { name: "CLK_USB_CTRL", offset: 0x054, reset: Some(0) },
    Modelled { name: "CLK_USB_DIV", offset: 0x058, reset: Some(1 << 8) },
    Modelled { name: "CLK_USB_SELECTED", offset: 0x05C, reset: Some(1) },
    Modelled { name: "CLK_ADC_CTRL", offset: 0x060, reset: Some(0) },
    Modelled { name: "CLK_ADC_DIV", offset: 0x064, reset: Some(1 << 8) },
    Modelled { name: "CLK_ADC_SELECTED", offset: 0x068, reset: Some(1) },
    Modelled { name: "CLK_RTC_CTRL", offset: 0x06C, reset: Some(0) },
    Modelled { name: "CLK_RTC_DIV", offset: 0x070, reset: Some(1 << 8) },
    Modelled { name: "CLK_RTC_SELECTED", offset: 0x074, reset: Some(1) },
    Modelled { name: "CLK_SYS_RESUS_CTRL", offset: 0x078, reset: Some(0xFF) },
    Modelled { name: "CLK_SYS_RESUS_STATUS", offset: 0x07C, reset: Some(0) },
    Modelled { name: "FC0_REF_KHZ", offset: 0x080, reset: Some(0) },
    Modelled { name: "FC0_MIN_KHZ", offset: 0x084, reset: Some(0) },
    Modelled { name: "FC0_MAX_KHZ", offset: 0x088, reset: Some(0x01FF_FFFF) },
    Modelled { name: "FC0_DELAY", offset: 0x08C, reset: Some(1) },
    Modelled { name: "FC0_INTERVAL", offset: 0x090, reset: Some(8) },
    Modelled { name: "FC0_SRC", offset: 0x094, reset: Some(0) },
    Modelled { name: "FC0_STATUS", offset: 0x098, reset: Some(0) },
    Modelled { name: "FC0_RESULT", offset: 0x09C, reset: Some(0) },
    // Every clock is enabled (section 2.15.3.5).
    Modelled { name: "WAKE_EN0", offset: 0x0A0, reset: Some(0xFFFF_FFFF) },
    Modelled { name: "WAKE_EN1", offset: 0x0A4, reset: Some(0x0000_7FFF) },
    Modelled { name: "SLEEP_EN0", offset: 0x0A8, reset: Some(0xFFFF_FFFF) },
    Modelled { name: "SLEEP_EN1", offset: 0x0AC, reset: Some(0x0000_7FFF) },
    // They reset to 0, and read what is enabled once the chip runs.
    Modelled { name: "ENABLED0", offset: 0x0B0, reset: None },
    Modelled { name: "ENABLED1", offset: 0x0B4, reset: None },
    Modelled { name: "INTR", offset: 0x0B8, reset: Some(0) },
    Modelled { name: "INTE", offset: 0x0BC, reset: Some(0) },
    Modelled { name: "INTF", offset: 0x0C0, reset: Some(0) },
    Modelled { name: "INTS", offset: 0x0C4, reset: Some(0) },
];

/// The RP2350's: tables 576 to 620.
pub(crate) static RP2350: Variant = {
    use Source::*;
    const OTHERS: &[Source] = &[PllUsb, PllSys, Rosc, Xosc, Pin(0), Pin(1)];
    const TEST: Source = Untold("a clock source that the datasheet only names");
    // Tables 576, 579, 582 and 585. The last two have the ring oscillator's
    // phase-shifted output.
    const FOR_PINS: &[Source] = &[
        PllSys,
        Pin(0),
        Pin(1),
        PllUsb,
        TEST,
        Rosc,
        Xosc,
        Lposc,
        Sys,
        Clock(1),
        Clock(2),
        Ref,
        Clock(0),
        Clock(3),
        TEST,
    ];
    const fn output(ctrl: u32) -> Generator {
        let ctrl_bits = WITH_PHASE | DC50;
        Generator { ctrl, ctrl_bits, div_bits: 0xFFFF_FFFF, sources: FOR_PINS }
    }
    const fn other(ctrl: u32, div_bits: u32, sources: &'static [Source]) -> Generator {
        Generator { ctrl, ctrl_bits: WITH_PHASE, div_bits, sources }
    }
    Variant {
        registers: RP2350_REGISTERS,
        generators: [
            Generator {
                ctrl: 0x048,
                ctrl_bits: ENABLE | KILL | AUXSRC,
                div_bits: 3 << 16,
                sources: &[Sys, PllSys, PllUsb, Rosc, Xosc, Pin(0), Pin(1)],
            },
            other(0x060, 15 << 16, OTHERS),
            other(0x06C, 15 << 16, OTHERS),
            other(0x054, 3 << 16, &[Sys, PllSys, PllUsb, Pin(0), Pin(1)]),
            output(0x000),
            output(0x00C),
            output(0x018),
            output(0x024),
        ],
        ref_sources: &[PllUsb, Pin(0), Pin(1), TEST],
        ref_src_3: Some(Lposc),
        ref_int: 0xFF << 16,
        // "The maximum clk_ref frequency is 25 MHz" (section 8.2.2).
        ref_max_hz: Some(25_000_000),
        sys_sources: &[PllSys, PllUsb, Rosc, Xosc, Pin(0), Pin(1)],
        // "For the system PLL this is 150 MHz" (section 8.6.3).
        sys_max: (150_000_000, "a clk_sys of more than 150 MHz"),
        int_at: 16,
        // "0 -> max+1" (table 577).
        int_0: None,
        enabled: 1 << 28,
        resus_ctrl: 0x084,
        wake_en0: 0x0AC,
        intr: 0x0C4,
        counter: 0x08C,
        // Table 616. The fourth is the ring oscillator's phase-shifted output.
        counted: &[
            PllSys,
            PllUsb,
            Rosc,
            Rosc,
            Xosc,
            Pin(0),
            Pin(1),
            Ref,
            Sys,
            Clock(0),
            Clock(1),
            Clock(2),
            Clock(3),
            Lposc,
            TEST,
            TEST,
        ],
        gates: &gates::RP2350,
        tick_outlasts_watchdog: false,
        dividers_outlast_watchdog: false,
    }
};

const RP2350_REGISTERS: &[Modelled] = &[
    Modelled { name: "CLK_GPOUT0_CTRL", offset: 0x000, reset: Some(0) },
    Modelled { name: "CLK_GPOUT0_DIV", offset: 0x004, reset: Some(1 << 16) },
    Modelled { name: "CLK_GPOUT0_SELECTED", offset: 0x008, reset: Some(1) },
    Modelled { name: "CLK_GPOUT1_CTRL", offset: 0x00C, reset: Some(0) },
    Modelled { name: "CLK_GPOUT1_DIV", offset: 0x010, reset: Some(1 << 16) },
    Modelled { name: "CLK_GPOUT1_SELECTED", offset: 0x014, reset: Some(1) },
    Modelled { name: "CLK_GPOUT2_CTRL", offset: 0x018, reset: Some(0) },
    Modelled { name: "CLK_GPOUT2_DIV", offset: 0x01C, reset: Some(1 << 16) },
    Modelled { name: "CLK_GPOUT2_SELECTED", offset: 0x020, reset: Some(1) },
    Modelled { name: "CLK_GPOUT3_CTRL", offset: 0x024, reset: Some(0) },
    Modelled { name: "CLK_GPOUT3_DIV", offset: 0x028, reset: Some(1 << 16) },
    Modelled { name: "CLK_GPOUT3_SELECTED", offset: 0x02C, reset: Some(1) },
    Modelled { name: "CLK_REF_CTRL", offset: 0x030, reset: Some(0) },
    Modelled { name: "CLK_REF_DIV", offset: 0x034, reset: Some(1 << 16) },
    Modelled { name: "CLK_REF_SELECTED", offset: 0x038, reset: Some(1) },
    // The reset value differs by the chip's revision (section 8.1.1), and the
    // one that table 593 gives for CLK_SYS_SELECTED does not follow it.
    Modelled { name: "CLK_SYS_CTRL", offset: 0x03C, reset: None },
    Modelled { name: "CLK_SYS_DIV", offset: 0x040, reset: Some(1 << 16) },
    Modelled { name: "CLK_SYS_SELECTED", offset: 0x044, reset: None },
    Modelled { name: "CLK_PERI_CTRL", offset: 0x048, reset: Some(0) },
    Modelled { name: "CLK_PERI_DIV", offset: 0x04C, reset: Some(1 << 16) },
    Modelled { name: "CLK_PERI_SELECTED", offset: 0x050, reset: Some(1) },
    Modelled { name: "CLK_HSTX_CTRL", offset: 0x054, reset: Some(0) },
    Modelled { name: "CLK_HSTX_DIV", offset: 0x058, reset: Some(1 << 16) },
    Modelled { name: "CLK_HSTX_SELECTED", offset: 0x05C, reset: Some(1) },
    Modelled { name: "CLK_USB_CTRL", offset: 0x060, reset: Some(0) },
    Modelled { name: "CLK_USB_DIV", offset: 0x064, reset: Some(1 << 16) },
    Modelled { name: "CLK_USB_SELECTED", offset: 0x068, reset: Some(1) },
    Modelled { name: "CLK_ADC_CTRL", offset: 0x06C, reset: Some(0) },
    Modelled { name: "CLK_ADC_DIV", offset: 0x070, reset: Some(1 << 16) },
    Modelled { name: "CLK_ADC_SELECTED", offset: 0x074, reset: Some(1) },
    Modelled { name: "CLK_SYS_RESUS_CTRL", offset: 0x084, reset: Some(0xFF) },
    Modelled { name: "CLK_SYS_RESUS_STATUS", offset: 0x088, reset: Some(0) },
    Modelled { name: "FC0_REF_KHZ", offset: 0x08C, reset: Some(0) },
    Modelled { name: "FC0_MIN_KHZ", offset: 0x090, reset: Some(0) },
    Modelled { name: "FC0_MAX_KHZ", offset: 0x094, reset: Some(0x01FF_FFFF) },
    Modelled { name: "FC0_DELAY", offset: 0x098, reset: Some(1) },
    Modelled { name: "FC0_INTERVAL", offset: 0x09C, reset: Some(8) },
    Modelled { name: "FC0_SRC", offset: 0x0A0, reset: Some(0) },
    Modelled { name: "FC0_STATUS", offset: 0x0A4, reset: Some(0) },
    Modelled { name: "FC0_RESULT", offset: 0x0A8, reset: Some(0) },
    Modelled { name: "WAKE_EN0", offset: 0x0AC, reset: Some(0xFFFF_FFFF) },
    Modelled { name: "WAKE_EN1", offset: 0x0B0, reset: Some(0x7FFF_FFFF) },
    Modelled { name: "SLEEP_EN0", offset: 0x0B4, reset: Some(0xFFFF_FFFF) },
    Modelled { name: "SLEEP_EN1", offset: 0x0B8, reset: Some(0x7FFF_FFFF) },
    // They reset to 0, and read what is enabled once the chip runs.
    Modelled { name: "ENABLED0", offset: 0x0BC, reset: None },
    Modelled { name: "ENABLED1", offset: 0x0C0, reset: None },
    Modelled { name: "INTR", offset: 0x0C4, reset: Some(0) },
    Modelled { name: "INTE", offset: 0x0C8, reset: Some(0) },
    Modelled { name: "INTF", offset: 0x0CC, reset: Some(0) },
    Modelled { name: "INTS", offset: 0x0D0, reset: Some(0) },
];
