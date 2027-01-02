//! The gates of the clocks at their destinations, and the SLEEP state, which
//! has gates of its own: RP2040 datasheet sections 2.11.1, 2.11.2 and 2.15.3.5.
//!
//! WAKE_EN0 and WAKE_EN1 have an enable for each destination of a clock, for
//! while the system is awake, and SLEEP_EN0 and SLEEP_EN1 one for the SLEEP
//! state. The system is in it while both processors are asleep and the DMA has
//! no channel busy. Section 2.11.5.1 has it "necessary to enable deep sleep on
//! both proc0 and proc1", and sections 2.11.2 and 2.15.3.5.2 only have both in
//! sleep, which is enough on an RP2040 B1.
//!
//! A core that wakes may fetch a wrong word from the SRAM, if that or the bus
//! fabric had no clock. On an RP2040 B1 the first word that it fetched was: it
//! skipped the two instructions there in one case, and had a HardFault in the
//! others. That is a finding, and the model runs the right code. Each time all
//! banks of the SRAM were without their clock.
//!
//! A peripheral whose clock is gated "will be in the same state as prior to the
//! clock being disabled" once that runs again (section 2.11.1). What an access
//! to its registers does until then, the datasheet does not say. It is a
//! finding for the peripherals that an RP2040 B1 was tried with: it lost a
//! write, and a read gave the register or 0, see [`without_clock`]. For the
//! others it is a fault. What counts cycles stands still: the PIO blocks, the
//! PWM, the I2Cs and the timer, which are each in a clock domain of their own,
//! and the UARTs, the SPIs, the USB controller and the ADC, whose domains have
//! the gate of the other clock that they have. The timer does not count the
//! ticks that come while it has no clock.
//!
//! The others work on without `clk_sys`, as the Pico SDK (`pico_low_power`)
//! needs: it wakes the chip with an interrupt of IO_BANK0, or of the RTC with
//! `clk_rtc` alone, while they have no `clk_sys`, and with the timer while the
//! watchdog, which has the tick generator, has none.
//!
//! Not modelled, and faults: gating the clock of a memory or the XIP while the
//! system is awake, a gate of the DMA that closes while a channel is busy, of
//! the watchdog while it is enabled, of `clk_rtc` while the RTC is enabled or
//! of `clk_usb` while the USB controller is on the bus, a UART, an SPI, the ADC
//! or the USB controller that is enabled and has its other clock without
//! `clk_sys`, and the SLEEP state while the frequency counter counts, unless it
//! keeps the clock of CLOCKS, or while processor 1 is held in reset.
//!
//! The gates act from the next edge of the system clock.
//!
//! The RP2350 has these registers too (RP2350 datasheet sections 6.5.1, 6.5.2
//! and 8.1.3.5), and no chip was tried: an access without the clock is a fault
//! for every peripheral. The first fetch of a core that wakes is right, as a
//! "handshake holds the processors off the bus until the clocks are
//! re-enabled". Its tick generators have a gate of `clk_ref`, without which
//! they stand still, with the timers and the watchdog that count their ticks.
//! Its PIO blocks are one peripheral of the model, so it is a fault to gate the
//! clock of one that is out of reset while another keeps its own.
//!
//! A Hazard3 tells the chip that it sleeps with msleep.POWERDOWN. Whether a WFI
//! or h3.block without it counts as sleep is not clear, and a fault if the
//! SLEEP state would change anything: section 8.1.6.6 only needs both cores to
//! be "waiting for an interrupt", and no "processor core" to "be requesting
//! clocks".
//!
//! ENABLED0 and ENABLED1 show the state of each enable as the clock itself has
//! it. So the bit of a generator that is stopped stays as it was: on an RP2040
//! B1 those of `clk_adc`, `clk_rtc`, `clk_usb` and `clk_peri` stayed set. It is
//! 0 until the generator first runs, as after reset (tables 252 and 253). The
//! time that an enable takes, which the chip showed for the slow `clk_rtc`, has
//! no model.
// TODO: check on hardware whether a core that wakes with its code in the flash
// or the ROM fetches a wrong word too, or reads a wrong vector from the SRAM.

#[cfg(all(test, feature = "rp2040"))]
mod tests;

use microsim_core::chip::DomainId;
use microsim_core::peripheral::Signal;

use crate::Shared;

/// A set of destinations: the bits of WAKE_EN0, and those of WAKE_EN1 from bit
/// 32 on.
pub(crate) type Mask = u64;

/// The gates of a chip: which destination each bit of its registers is.
pub(crate) struct Layout {
    /// Every destination that the chip has.
    all: Mask,
    clocks: Mask,
    busfabric: Mask,
    dma: Mask,
    /// `clk_ref` at the tick generators, if that has a gate.
    ticks: Mask,
    /// The gate of the SIO.
    pub(crate) sio: Mask,
    /// What only the SLEEP state can gate here.
    memories: Mask,
    /// The destinations in the order of [`To::ALL`], and the gate of `clk_sys`
    /// to the same peripheral.
    to: [(Mask, Mask); 7],
    /// What the registers of each peripheral need, by its name, for those that
    /// have a gate that can close while the system is awake.
    registers: &'static [(&'static str, Mask)],
    /// What an access without the clock does, as [`Layout::without_clock`] has
    /// it: the name of the peripheral, for a finding, and whether a read gives
    /// the register.
    measured: &'static [(&'static str, &'static str, bool)],
    /// The banks of the SRAM that an address is in, if a core that wakes there
    /// may fetch a wrong word without their clock.
    sram_banks: fn(u32) -> Option<Mask>,
}

/// Each chip has one, which is itself alone.
impl PartialEq for Layout {
    fn eq(&self, other: &Layout) -> bool {
        std::ptr::eq(self, other)
    }
}

impl Eq for Layout {}

/// The RP2040's: tables 248 and 249.
pub(crate) static RP2040: Layout = Layout {
    all: 0x7FFF_FFFF_FFFF,
    clocks: 1 << 0,
    busfabric: 1 << 4,
    dma: 1 << 5,
    ticks: 0,
    sio: 1 << 23,
    // The ROM, the SRAM and the XIP.
    memories: 1 << 19 | 0x3F << 28 | 1 << 45,
    to: [
        (1 << 38, 1 << 39),
        (1 << 40, 1 << 41),
        (1 << 24, 1 << 25),
        (1 << 26, 1 << 27),
        (1 << 43, 1 << 42),
        (1 << 1, 1 << 2),
        (1 << 21, 1 << 22),
    ],
    registers: &[
        ("ADC", 1 << 2),
        ("BUSCTRL", 1 << 3),
        ("DMA", 1 << 5),
        ("I2C0", 1 << 6),
        ("I2C1", 1 << 7),
        ("IO_BANK0", 1 << 8),
        ("IO_QSPI", 1 << 8),
        ("VREG_AND_CHIP_RESET", 1 << 10),
        ("PADS_BANK0", 1 << 11),
        ("PADS_QSPI", 1 << 11),
        ("PIO0", 1 << 12),
        ("PIO1", 1 << 13),
        ("PLL_SYS", 1 << 14),
        ("PLL_USB", 1 << 15),
        ("PSM", 1 << 16),
        ("PWM", 1 << 17),
        ("RESETS", 1 << 18),
        ("ROSC", 1 << 20),
        ("RTC", 1 << 22),
        ("SIO", 1 << 23),
        ("SPI0", 1 << 25),
        ("SPI1", 1 << 27),
        ("SYSCFG", 1 << 34),
        ("SYSINFO", 1 << 35),
        ("TBMAN", 1 << 36),
        ("TIMER", 1 << 37),
        ("UART0", 1 << 39),
        ("UART1", 1 << 41),
        ("USBCTRL_REGS", 1 << 42),
        ("WATCHDOG", 1 << 44),
        ("XOSC", 1 << 46),
    ],
    measured: &[
        ("I2C0", "the accessed I2C0", true),
        ("I2C1", "the accessed I2C1", true),
        ("IO_BANK0", "the accessed IO_BANK0 or IO_QSPI", true),
        ("PADS_BANK0", "the accessed PADS_BANK0 or PADS_QSPI", true),
        ("PWM", "the accessed PWM", true),
        ("RTC", "the accessed RTC", true),
        ("SIO", "the accessed SIO", true),
        ("TIMER", "the accessed TIMER", true),
        ("ADC", "the accessed ADC", false),
        ("PIO0", "the accessed PIO0", false),
        ("PIO1", "the accessed PIO1", false),
        ("SPI0", "the accessed SPI0", false),
        ("SPI1", "the accessed SPI1", false),
        ("UART0", "the accessed UART0", false),
        ("UART1", "the accessed UART1", false),
    ],
    // The banks 0 to 3 have the words in turn, and the banks 4 and 5 are 4 kB
    // each (section 2.6.2).
    sram_banks: |address| match address {
        0x2000_0000..0x2004_0000 => Some(0xF << 28),
        0x2004_0000..0x2004_1000 => Some(1 << 32),
        0x2004_1000..0x2004_2000 => Some(1 << 33),
        _ => None,
    },
};

/// The RP2350's: RP2350 tables 619 and 620.
pub(crate) static RP2350: Layout = Layout {
    all: 0x7FFF_FFFF_FFFF_FFFF,
    clocks: 1 << 0,
    busfabric: 1 << 6,
    dma: 1 << 7,
    ticks: 1 << 49,
    sio: 1 << 31,
    // The boot RAM, the OTP, the ROM, the ten banks of the SRAM and the XIP.
    memories: 1 << 4 | 0b11 << 15 | 1 << 27 | 0x3FF << 36 | 1 << 61,
    // The last is that of clk_hstx, in the place of the RP2040's clk_rtc.
    to: [
        (1 << 54, 1 << 55),
        (1 << 56, 1 << 57),
        (1 << 32, 1 << 33),
        (1 << 34, 1 << 35),
        (1 << 59, 1 << 58),
        (1 << 2, 1 << 3),
        (1 << 9, 1 << 10),
    ],
    registers: &[
        ("ACCESSCTRL", 1 << 1),
        ("ADC", 1 << 3),
        ("BUSCTRL", 1 << 5),
        ("DMA", 1 << 7),
        ("GLITCH_DETECTOR", 1 << 8),
        ("HSTX_CTRL", 1 << 10),
        ("I2C0", 1 << 11),
        ("I2C1", 1 << 12),
        ("IO_BANK0", 1 << 13),
        ("IO_QSPI", 1 << 13),
        ("PADS_BANK0", 1 << 17),
        ("PADS_QSPI", 1 << 17),
        ("PIO0", 1 << 18),
        ("PIO1", 1 << 19),
        ("PIO2", 1 << 20),
        ("PLL_SYS", 1 << 21),
        ("PLL_USB", 1 << 22),
        ("POWMAN", 1 << 23 | 1 << 24),
        ("PWM", 1 << 25),
        ("RESETS", 1 << 26),
        ("ROSC", 1 << 28),
        ("PSM", 1 << 29),
        ("SHA256", 1 << 30),
        ("SIO", 1 << 31),
        ("SPI0", 1 << 33),
        ("SPI1", 1 << 35),
        ("SYSCFG", 1 << 46),
        ("SYSINFO", 1 << 47),
        ("TBMAN", 1 << 48),
        ("TICKS", 1 << 49 | 1 << 50),
        ("TIMER0", 1 << 51),
        ("TIMER1", 1 << 52),
        ("TRNG", 1 << 53),
        ("UART0", 1 << 55),
        ("UART1", 1 << 57),
        ("USBCTRL_REGS", 1 << 58),
        ("WATCHDOG", 1 << 60),
        ("XOSC", 1 << 62),
    ],
    measured: &[],
    // "A system-level clock request handshake holds the processors off the bus
    // until the clocks are re-enabled" (section 6.5.2).
    sram_banks: |_| None,
};

impl Layout {
    /// The gates that the registers of the peripheral `name` need, if it has
    /// any that can close while the system is awake.
    pub(crate) fn of_registers(&self, name: &str) -> Mask {
        self.registers.iter().find(|one| one.0 == name).map_or(0, |one| one.1)
    }

    /// What an access does to the registers of the peripheral that `gate` gates
    /// while that is closed, as on an RP2040 B1: the peripheral, for a finding,
    /// and whether a read gives the register. If not, it gives 0. A write is
    /// lost. None for one that has not been tried.
    ///
    /// Of two that are alike, one has been tried.
    pub(crate) fn without_clock(&self, gate: Mask) -> Option<(&'static str, bool)> {
        let of = |&&(name, ..): &&(&str, _, _)| self.of_registers(name) == gate;
        self.measured.iter().find(of).map(|&(_, by, reads)| (by, reads))
    }

    /// "clk_sys_busfabric cannot be disabled in wake mode", and "clk_sys_clocks
    /// does not have a wake mode enable" (section 2.15.3.5.1, and section
    /// 8.1.3.5.1 of the RP2350's).
    fn always_awake(&self) -> Mask {
        self.clocks | self.busfabric
    }

    /// The gate of the clock to `to`, and that of `clk_sys` to the same
    /// peripheral.
    fn of(&self, to: To) -> (Mask, Mask) {
        self.to[To::ALL.iter().position(|&other| other == to).expect("it has every destination")]
    }
}

/// A destination of a clock other than `clk_sys`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum To {
    /// Of `clk_peri`.
    Uart(usize),
    Spi(usize),
    /// Of `clk_usb`, `clk_adc` and `clk_rtc`.
    Usb,
    Adc,
    Rtc,
}

/// Those of `clk_peri`, in the order of [`To::peri`].
pub(crate) const PERI: [To; 4] = [To::Uart(0), To::Uart(1), To::Spi(0), To::Spi(1)];

impl To {
    const ALL: [To; 7] =
        [To::Uart(0), To::Uart(1), To::Spi(0), To::Spi(1), To::Usb, To::Adc, To::Rtc];

    /// Its place among those of `clk_peri`.
    pub(crate) fn peri(self) -> usize {
        PERI.iter().position(|&to| to == self).expect("it is a destination of clk_peri")
    }
}

/// What a peripheral of the [`Gated`] hears as its gate opens, and a timer as
/// its tick changes. It looks again
/// at what it waits for.
pub(crate) const CLOCK_RUNS: Signal = Signal { number: 1, data: [0; 2] };

/// A peripheral that stands still without `clk_sys`.
#[derive(Clone, Copy)]
pub(crate) struct Gated {
    /// The gate of its clock. Of several, one that is open lets it run.
    pub(crate) gate: Mask,
    /// The clock domain it is in, which has no other.
    pub(crate) domain: DomainId,
    /// The address of its registers.
    pub(crate) base: u32,
}

/// The gates of the RP2350's PIO blocks, which are one peripheral here.
pub(crate) const PIOS: Mask = 0b111 << 18;

/// What is at work that a closed gate may disturb.
pub(crate) struct AtWork {
    /// The gates of the RP2350's PIO blocks that are out of reset.
    pub(crate) pios: Mask,
    /// The UARTs and the SPIs that are enabled, one bit each.
    pub(crate) uarts: u32,
    pub(crate) spis: u32,
    pub(crate) usb: bool,
    pub(crate) adc: bool,
    pub(crate) dma: bool,
}

impl AtWork {
    pub(super) fn of(shared: &Shared) -> AtWork {
        let out = |name| shared.resets.bit(name).is_some_and(|bit| shared.held & bit == 0);
        let gates = &shared.clocks.gates;
        let pios = ["PIO0", "PIO1", "PIO2"].map(|name| match out(name) {
            true => gates.layout.of_registers(name) & PIOS,
            false => 0,
        });
        AtWork {
            pios: pios.into_iter().sum(),
            uarts: shared.uarts_enabled,
            spis: shared.spis_enabled,
            usb: shared.usb_attached,
            adc: shared.adc_enabled,
            dma: shared.dma_busy,
        }
    }
}

/// The gates, as their registers have them.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct Gates {
    pub(crate) layout: &'static Layout,
    /// WAKE_EN0 and WAKE_EN1.
    wake: Mask,
    /// SLEEP_EN0 and SLEEP_EN1.
    sleep: Mask,
    /// The system is in the SLEEP state.
    asleep: bool,
    /// The bits of [`To`] in ENABLED0 and ENABLED1.
    enabled: Mask,
}

impl Gates {
    /// As after reset: "by default all clocks are enabled" (section
    /// 2.15.3.5).
    pub(crate) fn new(layout: &'static Layout) -> Gates {
        Gates { layout, wake: layout.all, sleep: layout.all, asleep: false, enabled: 0 }
    }

    /// The gates that are open.
    fn open(&self) -> Mask {
        if self.asleep { self.sleep } else { self.wake | self.layout.always_awake() }
    }

    /// Whether every gate of `mask` is open.
    pub(crate) fn has(&self, mask: Mask) -> bool {
        mask & !self.open() == 0
    }

    /// Whether any gate of `mask` is open.
    pub(crate) fn has_any(&self, mask: Mask) -> bool {
        mask & self.open() != 0
    }

    /// Whether `clk_ref` reaches the tick generators.
    pub(crate) fn has_ticks(&self) -> bool {
        self.has(self.layout.ticks)
    }

    /// Whether the clock of `to` reaches it.
    pub(crate) fn reaches(&self, to: To) -> bool {
        self.has(self.layout.of(to).0)
    }

    /// Whether the SLEEP state has other gates open than the system has awake.
    pub(crate) fn sleep_differs(&self) -> bool {
        Gates { asleep: true, ..*self }.open() != Gates { asleep: false, ..*self }.open()
    }

    /// Whether the SLEEP state, if the system is in it, leaves the SRAM at
    /// `address` or the way there without a clock. An address elsewhere never
    /// is.
    pub(crate) fn sleeps_without_sram(&self, address: u32) -> bool {
        let banks = (self.layout.sram_banks)(address);
        self.asleep && banks.is_some_and(|banks| !self.has(banks | self.layout.busfabric))
    }

    /// With the system in the SLEEP state, or awake.
    pub(crate) fn with_asleep(self, asleep: bool) -> Gates {
        Gates { asleep, ..self }
    }

    /// Whether the SLEEP state keeps the clock of CLOCKS.
    pub(crate) fn keeps_clocks_asleep(&self) -> bool {
        self.sleep & self.layout.clocks != 0
    }

    /// The register `register` of WAKE_EN0, WAKE_EN1, SLEEP_EN0 and SLEEP_EN1,
    /// in this order.
    ///
    /// The datasheet does not say what the reserved bits of WAKE_EN1 and
    /// SLEEP_EN1 read. They read 0 here, as in the reset value that Raspberry
    /// Pi's SVD gives.
    pub(super) fn register(&self, register: u32) -> u32 {
        let mask = if register < 2 { self.wake } else { self.sleep };
        (mask >> (32 * (register % 2))) as u32
    }

    /// With `value` in that register.
    pub(super) fn with_register(
        mut self,
        register: u32,
        value: u32,
    ) -> Result<Gates, &'static str> {
        let at = 32 * (register % 2);
        let mask = if register < 2 { &mut self.wake } else { &mut self.sleep };
        *mask = (*mask & !(0xFFFF_FFFF << at) | Mask::from(value) << at) & self.layout.all;
        match self.layout.memories & !self.wake == 0 {
            true => Ok(self),
            false => Err("the clock of a memory disabled in wake mode (WAKE_EN0, WAKE_EN1)"),
        }
    }

    /// ENABLED0 or ENABLED1, "the state of the clock enable" (RP2040 tables 252
    /// and 253).
    pub(super) fn enabled(&self, register: u32) -> u32 {
        let others = To::ALL.into_iter().fold(0, |others, to| others | self.layout.of(to).0);
        ((self.open() & !others | self.enabled) >> (32 * register)) as u32
    }

    /// With the enables of the clocks that run, as `runs` says, as the gates
    /// are now.
    pub(super) fn with_running(mut self, runs: impl Fn(To) -> bool) -> Gates {
        for to in To::ALL.into_iter().filter(|&to| runs(to)) {
            let mask = self.layout.of(to).0;
            self.enabled &= !mask;
            if self.reaches(to) {
                self.enabled |= mask;
            }
        }
        self
    }

    /// Whether the model has what these gates do to what is `at_work`.
    pub(super) fn check(&self, at_work: &AtWork) -> Result<(), &'static str> {
        let with =
            |to: To, works: bool| works && self.reaches(to) && !self.has(self.layout.of(to).1);
        let bit = |bits: u32, index: usize| bits >> index & 1 != 0;
        if self.has_any(PIOS) && !self.has(at_work.pios) {
            return Err("a PIO block without its clock while another has it");
        }
        if at_work.dma && !self.has(self.layout.dma) {
            return Err("the DMA without its clock while a channel is busy");
        }
        if (0..2).any(|index| with(To::Uart(index), bit(at_work.uarts, index))) {
            return Err("a UART that is enabled and has clk_peri without clk_sys");
        }
        if (0..2).any(|index| with(To::Spi(index), bit(at_work.spis, index))) {
            return Err("an SPI that is enabled and has clk_peri without clk_sys");
        }
        if with(To::Usb, at_work.usb) {
            return Err("the USB controller on the bus and with clk_usb without clk_sys");
        }
        if with(To::Adc, at_work.adc) {
            return Err("the ADC enabled and with clk_adc without clk_sys");
        }
        Ok(())
    }
}
