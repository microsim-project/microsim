//! The reset controller: RP2040 datasheet section 2.14, and RP2350 datasheet
//! section 7.5.
//!
//! RESET has a bit for each peripheral that software can reset, and holds
//! the peripheral in reset while the bit is set. "Every peripheral reset
//! by the reset controller is held in reset at power-up." What that does
//! to a peripheral is with [`Bus`](crate::bus::Bus).
//!
//! RESET_DONE has the bit of a peripheral set "once the peripheral is out
//! of reset". The datasheet does not say how long that takes.
// TODO: measure on hardware how long a peripheral takes to report that its
// reset is done. Here it is at once.
//!
//! WDSEL picks peripherals for a [watchdog](crate::watchdog) reset to reset. It
//! decides nothing if that resets the clock generators, as they all are reset
//! then, WDSEL too. If that resets nothing, WDSEL has an RP2040 B1 reset those
//! it picks for a moment. That has no model, and is a fault of the watchdog's.

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;

use crate::bus::{Block, Modelled, Refused};
use crate::pads_bank0::INPUTS_CHANGED;
use crate::{Shared, voltage_select};

const RESET: u32 = 0x000;
const WDSEL: u32 = 0x004;
const RESET_DONE: u32 = 0x008;

/// The peripherals that a chip's reset controller can reset, by the name it
/// has for each, in the order of their bits in RESET and RESET_DONE.
pub(crate) struct Bits(&'static [&'static str]);

impl Bits {
    /// Every peripheral's bit.
    pub(crate) const fn all(&self) -> u32 {
        (1 << self.0.len()) - 1
    }

    /// The bit of the peripheral called `name` in the chip's description, as a
    /// mask, if the reset controller can reset it.
    pub(crate) fn bit(&self, name: &str) -> Option<u32> {
        // The address map has these under other names than the reset
        // controller.
        let name = match name {
            "USBCTRL_REGS" => "USBCTRL",
            "HSTX_CTRL" | "HSTX_FIFO" => "HSTX",
            _ => name,
        };
        self.0.iter().position(|&other| other == name).map(|bit| 1 << bit)
    }

    /// Whether `bits` has the bit of `name`. It has not if there is none.
    pub(crate) fn has(&self, bits: u32, name: &str) -> bool {
        self.bit(name).is_some_and(|bit| bits & bit != 0)
    }
}

/// The RP2040's: tables 203 and 205.
pub(crate) static RP2040: Bits = Bits(&[
    "ADC",
    "BUSCTRL",
    "DMA",
    "I2C0",
    "I2C1",
    "IO_BANK0",
    "IO_QSPI",
    "JTAG",
    "PADS_BANK0",
    "PADS_QSPI",
    "PIO0",
    "PIO1",
    "PLL_SYS",
    "PLL_USB",
    "PWM",
    "RTC",
    "SPI0",
    "SPI1",
    "SYSCFG",
    "SYSINFO",
    "TBMAN",
    "TIMER",
    "UART0",
    "UART1",
    "USBCTRL",
]);

/// The RP2350's: tables 567 and 569 of its datasheet.
pub(crate) static RP2350: Bits = Bits(&[
    "ADC",
    "BUSCTRL",
    "DMA",
    "HSTX",
    "I2C0",
    "I2C1",
    "IO_BANK0",
    "IO_QSPI",
    "JTAG",
    "PADS_BANK0",
    "PADS_QSPI",
    "PIO0",
    "PIO1",
    "PIO2",
    "PLL_SYS",
    "PLL_USB",
    "PWM",
    "SHA256",
    "SPI0",
    "SPI1",
    "SYSCFG",
    "SYSINFO",
    "TBMAN",
    "TIMER0",
    "TIMER1",
    "TRNG",
    "UART0",
    "UART1",
    "USBCTRL",
]);

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    // Every peripheral's bit, as Bits::all has them.
    Modelled { name: "RESET", offset: RESET, reset: None },
    Modelled { name: "WDSEL", offset: WDSEL, reset: Some(0) },
    Modelled { name: "RESET_DONE", offset: RESET_DONE, reset: Some(0) },
];

#[derive(Default)]
pub(crate) struct Resets {
    /// The bit of each peripheral with a model, as a mask, and an address of
    /// it.
    bases: Vec<(u32, u32)>,
    wdsel: u32,
    /// It can be read at the aliases for atomic access. The RP2350's boot ROM
    /// does so, to give its write there time, and drops the value.
    reads_at_aliases: bool,
}

impl Resets {
    pub(crate) fn new(bases: Vec<(u32, u32)>, reads_at_aliases: bool) -> Resets {
        Resets { bases, wdsel: 0, reads_at_aliases }
    }
}

impl Block for Resets {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let shared = cx.shared::<Shared>();
        let (held, all) = (shared.held, shared.resets.all());
        match offset {
            RESET => Ok(held),
            WDSEL => Ok(self.wdsel),
            RESET_DONE => Ok(!held & all),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            RESET => {
                let bits = cx.shared::<Shared>().resets;
                // A PLL in reset gives no clock.
                let plls = ["PLL_SYS", "PLL_USB"].map(|name| bits.has(value, name));
                cx.shared::<Shared>().clocks.without_plls(plls).set(cx)?;
                let now = cx.clock.time_of_edge(cx.cycle);
                let shared = cx.shared_mut::<Shared>();
                let (held, released) = (value & !shared.held & bits.all(), shared.held & !value);
                let is = |peripherals: u32, name| bits.has(peripherals, name);
                for timer in &mut shared.timers {
                    if is(released, timer.name) {
                        timer.release(&shared.clocks, now);
                    }
                    if is(held, timer.name) {
                        timer.hold();
                    }
                }
                // The pins' edges count from when their bank leaves reset.
                if is(released, "IO_BANK0") {
                    shared.bank0_released = now;
                }
                if is(released, "IO_QSPI") {
                    shared.qspi_released = now;
                }
                // What a peripheral in reset no longer needs of the clocks.
                if is(held, "RTC") {
                    shared.rtc_free_from = Some(Time::ZERO);
                }
                for index in 0..2 {
                    if is(held, ["UART0", "UART1"][index]) {
                        shared.uarts_enabled &= !(1 << index);
                    }
                    if is(held, ["SPI0", "SPI1"][index]) {
                        shared.spis_enabled &= !(1 << index);
                    }
                }
                if is(held, "USBCTRL") {
                    shared.usb_attached = false;
                }
                if is(held, "DMA") {
                    shared.dma_busy = false;
                }
                if is(held, "ADC") {
                    shared.adc_enabled = false;
                }
                shared.hold(value & bits.all());
                // The chip resets each once the write is over. It is let go
                // again at once, as its Bus says what an access does while
                // RESETS holds it.
                for &(_, base) in self.bases.iter().filter(|(bit, _)| held & bit != 0) {
                    cx.peripheral_reset(base, true);
                    cx.peripheral_reset(base, false);
                }
                if is(held, "PADS_BANK0") {
                    let io_bank0 = self.bases.iter().find(|&&(bit, _)| is(bit, "IO_BANK0"));
                    io_bank0.iter().for_each(|io| cx.peripheral_signal(io.1, INPUTS_CHANGED));
                }
                // Pads that are now in reset act as after reset.
                Shared::settle(cx);
                voltage_select::settle(cx);
                Ok(())
            }
            WDSEL => {
                self.wdsel = value & cx.shared::<Shared>().resets.all();
                cx.shared_mut::<Shared>().resets_wdsel = self.wdsel;
                Ok(())
            }
            // Read-only in table 205, which does not say what a write does.
            RESET_DONE => Err(Refused::Unmodelled("a write to the read-only RESET_DONE")),
            _ => Err(Refused::NoModel),
        }
    }

    fn reads_at_aliases(&self) -> bool {
        self.reads_at_aliases
    }

    /// RESETS has no reset for itself.
    fn reset(&mut self) {}

    /// The peripherals' resets are the chip's, which sets them all.
    fn chip_reset(&mut self, _: Reset, cx: &mut BusCx) {
        self.wdsel = 0;
        cx.shared_mut::<Shared>().resets_wdsel = 0;
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_core::peripheral::Size;
    use microsim_core::{ComponentFault, PeripheralFault};

    use super::*;
    use crate::rp2040;
    use crate::tests::in_u1;

    const RESET: u32 = 0x4000_C000;
    const WDSEL: u32 = 0x4000_C004;
    const RESET_DONE: u32 = 0x4000_C008;

    /// Every peripheral of the reset controller is held in reset at power-up,
    /// and none reports done.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.14.1: "Every peripheral
    /// reset by the reset controller is held in reset at power-up." Tables 203
    /// and 205: bits 24 to 0 of RESET reset to 1, and those of RESET_DONE to 0.
    #[test]
    fn every_peripheral_is_held_in_reset_at_power_up() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF));
        assert_eq!(chip.read(RESET_DONE, Size::Word), Ok(0));
    }

    /// A peripheral whose reset is deasserted reports in RESET_DONE that it is
    /// out of reset.
    ///
    /// Section 2.14.2: "If the bit is cleared then the reset is deasserted",
    /// and RESET_DONE has "a bit for each peripheral, that gets set once the
    /// peripheral is out of reset". Tables 203 and 205: PADS_BANK0 is bit 8 and
    /// IO_QSPI bit 6.
    #[test]
    fn a_peripheral_whose_reset_is_deasserted_reports_that_it_is_done() {
        let mut chip = crate::tests::chip();
        // As the boot ROM does it: through the alias that clears bits.
        chip.write(RESET + 0x3000, Size::Word, 1 << 8 | 1 << 6).unwrap();
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF & !(1 << 8 | 1 << 6)));
        assert_eq!(chip.read(RESET_DONE, Size::Word), Ok(1 << 8 | 1 << 6));
        chip.write(RESET + 0x2000, Size::Word, 1 << 6).unwrap();
        assert_eq!(chip.read(RESET_DONE, Size::Word), Ok(1 << 8));
    }

    /// A reset of the chip holds every peripheral in reset again, and returns
    /// their registers to their reset values.
    ///
    /// Section 2.12.5: "The chip can also be reset by taking its RUN pin low".
    /// Tables 203 and 346: RESET resets to hold every peripheral, and a pad's
    /// control to 0x56.
    #[test]
    fn a_reset_of_the_chip_holds_every_peripheral_in_reset_again() {
        const GPIO0: u32 = 0x4001_C004;
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "PADS_BANK0");
        chip.write(GPIO0, Size::Word, 0x16).unwrap();
        assert_eq!(chip.reset(Reset::External), Ok(()));
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF));
        assert_eq!(chip.read(RESET_DONE, Size::Word), Ok(0));
        crate::tests::release(&mut chip, "PADS_BANK0");
        assert_eq!(chip.read(GPIO0, Size::Word), Ok(0x56));
    }

    /// WDSEL holds a bit for each peripheral.
    ///
    /// Table 204: WDSEL, at offset 0x004, has bits 24 to 0, which can be read
    /// and written and reset to 0. Bits 31 to 25 are reserved.
    #[test]
    fn the_watchdog_selection_holds_a_bit_for_each_peripheral() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(WDSEL, Size::Word), Ok(0));
        chip.write(WDSEL, Size::Word, 0xFFFF_FFFE).unwrap();
        assert_eq!(chip.read(WDSEL, Size::Word), Ok(0x01FF_FFFE));
        chip.reset(Reset::External).unwrap();
        assert_eq!(chip.read(WDSEL, Size::Word), Ok(0));
    }

    /// The reserved bits of RESET stay clear when written.
    ///
    /// Table 203: bits 31 to 25 of RESET are reserved.
    #[test]
    fn the_reserved_bits_of_reset_stay_clear() {
        let mut chip = crate::tests::chip();
        chip.write(RESET, Size::Word, 0xFFFF_FFFF).unwrap();
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF));
    }

    /// Each peripheral of the reset controller has its bit of RESET and
    /// RESET_DONE.
    ///
    /// Table 203 gives each peripheral its bit, from ADC in bit 0 to USBCTRL in
    /// bit 24, with SYSCFG in bit 18 and TIMER in bit 21. The SIO is not one of
    /// them.
    #[test]
    fn each_peripheral_has_its_bit_of_the_reset_tables() {
        let bit = |name| RP2040.bit(name);
        assert_eq!(bit("ADC"), Some(1 << 0));
        assert_eq!(bit("IO_QSPI"), Some(1 << 6));
        assert_eq!(bit("PADS_BANK0"), Some(1 << 8));
        assert_eq!(bit("PADS_QSPI"), Some(1 << 9));
        assert_eq!(bit("SYSCFG"), Some(1 << 18));
        assert_eq!(bit("TIMER"), Some(1 << 21));
        assert_eq!(bit("USBCTRL_REGS"), Some(1 << 24));
        assert_eq!(bit("SIO"), None);
        // Each name but JTAG's, which has no registers, is a peripheral of
        // the chip's description.
        let chip = rp2040::device();
        for &name in RP2040.0 {
            let described =
                chip.peripherals.iter().any(|peripheral| bit(&peripheral.name) == bit(name));
            assert_eq!(described, name != "JTAG", "{name}");
        }
    }

    /// A read of SYSCFG while the reset controller holds it in reset is a
    /// fault.
    ///
    /// Table 205: RESET_DONE "indicates that the peripheral's registers are
    /// ready to be accessed". The boot ROM's write to the NMI masks goes
    /// through only because it writes what they hold.
    #[test]
    fn syscfg_is_not_ready_until_its_reset_is_deasserted() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(0x4000_4000, Size::Word, 0), Ok(()));
        assert_eq!(
            chip.read(0x4000_4000, Size::Word),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "SYSCFG".into(),
                fault: PeripheralFault::Unmodelled {
                    what: "a read while RESETS holds it in reset"
                }
            }))
        );
        crate::tests::release(&mut chip, "SYSCFG");
        assert_eq!(chip.read(0x4000_4000, Size::Word), Ok(0));
    }

    /// A peripheral in reset requests no interrupt, from the cycle it is put
    /// into reset at.
    ///
    /// Section 2.14.1: a peripheral in reset is as after reset, where no
    /// interrupt of any is enabled. Table 81 has the interrupts' numbers.
    #[test]
    fn a_peripheral_in_reset_requests_no_interrupt() {
        // Each with a register that forces its first interrupt, which comes
        // after the one that enables it, and that interrupt's number.
        for (name, forces, number) in [
            ("TIMER", 0x4005_403C, 0),
            ("PWM", 0x4005_00AC, 4),
            ("PIO0", 0x5020_0130, 7),
            ("DMA", 0x5000_0408, 11),
            ("ADC", 0x4004_C01C, 22),
            ("RTC", 0x4005_C028, 25),
        ] {
            // wfi, and a branch back to it.
            let mut chip = crate::tests::chip_running(&[0x30, 0xBF, 0xFD, 0xE7]);
            crate::tests::release(&mut chip, name);
            chip.write(forces - 4, Size::Word, 1).unwrap();
            chip.write(forces, Size::Word, 1).unwrap();
            crate::tests::assert_drops_its_interrupt(&mut chip, name, number);
        }
    }

    /// A PLL in reset is powered down, and a reset of the PLL that the system
    /// clock runs from is a fault.
    ///
    /// Table 203: PLL_SYS is bit 12 of RESET. A PLL in reset is powered down,
    /// as its PWR resets to (table 277), and its registers are as after reset
    /// when it comes out. The clock that runs from it would stop.
    #[test]
    fn a_pll_in_reset_is_off_and_one_that_the_system_clock_runs_from_cannot_be_reset() {
        let mut chip = crate::tests::chip_with_xosc();
        // 12 MHz * 125 / 6 / 2 is 125 MHz.
        chip.write(0x4002_8008, Size::Word, 125).unwrap();
        chip.write(0x4002_800C, Size::Word, 6 << 16 | 2 << 12).unwrap();
        chip.write(0x4002_8004, Size::Word, 0x04).unwrap();
        crate::tests::pll_lock(&mut chip);
        chip.write(0x4000_803C, Size::Word, 1).unwrap();
        let what = "a clock from a PLL that has no output";
        assert_eq!(
            chip.write(RESET + 0x2000, Size::Word, 1 << 12),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "RESETS".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
        chip.write(0x4000_803C, Size::Word, 0).unwrap();
        chip.write(RESET + 0x2000, Size::Word, 1 << 12).unwrap();
        chip.write(RESET + 0x3000, Size::Word, 1 << 12).unwrap();
        // Not locked, and powered down.
        assert_eq!(chip.read(0x4002_8000, Size::Word), Ok(1));
        assert_eq!(chip.read(0x4002_8004, Size::Word), Ok(0x2D));
        assert_eq!(
            chip.write(0x4000_803C, Size::Word, 1),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "CLOCKS".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
    }
}
