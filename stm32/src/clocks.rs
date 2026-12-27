//! The clock tree as the peripherals see it. The chip owns it, in
//! [`crate::Shared`]: RCC sets it, FLASH's wait states limit it, and other
//! peripherals run on its clocks.
//!
//! The chip's clock, which the core and every peripheral count, is HCLK.
//! An APB peripheral runs on PCLK, HCLK divided by the APB prescaler, so a
//! PCLK cycle is that many HCLK cycles. The F3 has two APBs, each with its
//! own prescaler: APB1 with PCLK1, and APB2 with PCLK2 (RM0316 rev 10
//! section 9.2). The U5 has a third, APB3 with PCLK3.
// TODO: on hardware, which HCLK edges the PCLK edges fall on after the
// prescaler changes. The model counts PCLK cycles from wherever a
// peripheral starts counting.

use microsim_core::PeripheralFault;
use microsim_core::sim::{Rate, Time};

use crate::Description;

/// An APB, whose PCLK clocks the peripherals on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Apb {
    /// APB1, or the only APB of a chip that has one.
    One,
    /// APB2, on a chip with two or three.
    Two,
    /// APB3, on a chip with three.
    Three,
}

/// The APB that `peripheral` is on, as the RCC register with its clock enable
/// names it, or None for one off the APBs.
///
/// RM0316 rev 10 sections 9.4.7 and 9.4.8 give the STM32F3 RCC_APB2ENR for
/// APB2 and RCC_APB1ENR for APB1. RM0490 rev 6 sections 6.4.14 and 6.4.15 give
/// the STM32C0 RCC_APBENR1 and RCC_APBENR2, both for its one APB, as RM0444
/// does the STM32G0. RM0456 rev 7 sections 11.8.33 to 11.8.36 give the STM32U5
/// RCC_APB1ENR1 and RCC_APB1ENR2, RCC_APB2ENR and RCC_APB3ENR.
pub fn apb_of(chip: &Description, peripheral: &str) -> Option<Apb> {
    let gate = chip.gates.iter().find(|gate| gate.peripheral == peripheral)?;
    let rcc = chip.peripherals.iter().find(|rcc| rcc.name == "RCC")?;
    let register =
        rcc.registers.iter().find(|register| register.address - rcc.base == gate.register)?;
    match register.name.as_str() {
        "APB2ENR" => Some(Apb::Two),
        "APB3ENR" => Some(Apb::Three),
        name if name.starts_with("APB") => Some(Apb::One),
        _ => None,
    }
}

#[derive(Clone, Debug)]
pub struct Clocks {
    hclk: Rate,
    apb_divider: u64,
    /// APB2's, on a chip with two APBs. It is 1 on the others.
    apb2_divider: u64,
    /// APB3's, on a chip with three APBs. It is 1 on the others.
    apb3_divider: u64,
    /// RCC_DCKCFGR's TIMPRE, on a chip that has it.
    fast_timers: bool,
    /// FLASH_ACR LATENCY: wait states on a flash read.
    flash_latency: u32,
    limits: FlashLimits,
    /// The voltage range of the core's regulator, from 1.
    range: usize,
    /// The higher range that the voltage is rising to, and when it is there.
    rising: Option<(usize, Time)>,
    /// Why the clocks that run rule out each range, from range 1, if they do.
    /// RCC keeps it.
    pub ruled_out: [Option<PeripheralFault>; 4],
    /// Peripherals running now whose timing counts PCLK cycles.
    on_pclk: u32,
    /// Peripherals running now that count the HSI's periods in HCLK cycles.
    on_hsi: u32,
    /// Peripherals running now that count SYSCLK's cycles as HCLK's.
    on_sysclk: u32,
    /// When the HSI is ready, while it is on, for the peripherals that it
    /// clocks besides SYSCLK. RCC keeps it, on chips where it can clock them.
    pub hsi_ready_at: Option<Time>,
}

/// The highest HCLK frequency for each number of flash wait states, a list
/// for each voltage range from range 1.
///
/// More wait states than a range lists allow no faster a clock than its
/// last.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlashLimits {
    ranges: &'static [&'static [u64]],
    /// The range that the chip is in after a reset.
    reset_range: usize,
}

impl FlashLimits {
    /// RM0490 rev 6 table 14: one range, 24 MHz with no wait state and
    /// 48 MHz with one.
    pub const C0: FlashLimits = FlashLimits::new(&[&[24_000_000, 48_000_000]]);

    /// RM0444 rev 6 table 13: in range 1, 24, 48 and 64 MHz with 0, 1 and 2
    /// wait states, and in range 2, 8 and 16 MHz with 0 and 1. The table
    /// gives range 2 no frequency for 2 wait states.
    pub const G0: FlashLimits =
        FlashLimits::new(&[&[24_000_000, 48_000_000, 64_000_000], &[8_000_000, 16_000_000]]);

    /// RM0316 rev 10 section 4.5.1: one range, 24, 48 and 72 MHz with 0, 1
    /// and 2 wait states.
    pub const F3: FlashLimits = FlashLimits::new(&[&[24_000_000, 48_000_000, 72_000_000]]);

    /// RM0383 rev 4 table 5: a range for a supply from 2.7 V, from 2.4 V, from
    /// 2.1 V and from 1.71 V. See [`crate::supply`].
    pub const F4: FlashLimits = FlashLimits::new(&[
        &[30_000_000, 64_000_000, 90_000_000, 100_000_000],
        &[24_000_000, 48_000_000, 72_000_000, 96_000_000, 100_000_000],
        &[18_000_000, 36_000_000, 54_000_000, 72_000_000, 90_000_000, 100_000_000],
        &[16_000_000, 32_000_000, 48_000_000, 64_000_000, 80_000_000, 96_000_000, 100_000_000],
    ]);

    /// RM0456 rev 7 table 54, for LPM = 0: VCORE ranges 1 to 4, with 0 to 4
    /// wait states. Section 10.5.4: range 4 is "selected after reset".
    pub const U5: FlashLimits = FlashLimits {
        ranges: &[
            &[32_000_000, 64_000_000, 96_000_000, 128_000_000, 160_000_000],
            &[30_000_000, 60_000_000, 90_000_000, 110_000_000],
            &[24_000_000, 48_000_000, 55_000_000],
            &[12_000_000, 25_000_000],
        ],
        reset_range: 4,
    };

    /// RM0456 rev 7 table 55, for LPM = 1: in VCORE ranges 1 to 3, 10 MHz more
    /// with each wait state, up to the range's last frequency in table 54.
    pub const U5_LOW_POWER: FlashLimits = FlashLimits {
        ranges: &[
            &[
                10_000_000,
                20_000_000,
                30_000_000,
                40_000_000,
                50_000_000,
                60_000_000,
                70_000_000,
                80_000_000,
                90_000_000,
                100_000_000,
                110_000_000,
                120_000_000,
                130_000_000,
                140_000_000,
                150_000_000,
                160_000_000,
            ],
            &[
                10_000_000,
                20_000_000,
                30_000_000,
                40_000_000,
                50_000_000,
                60_000_000,
                70_000_000,
                80_000_000,
                90_000_000,
                100_000_000,
                110_000_000,
            ],
            &[10_000_000, 20_000_000, 30_000_000, 40_000_000, 50_000_000, 55_000_000],
            &[8_000_000, 16_000_000, 25_000_000],
        ],
        reset_range: 4,
    };

    /// The limits `ranges`, a list for each voltage range from range 1, of
    /// the highest HCLK frequency in Hz with 0, 1 and more wait states, for a
    /// chip that is in range 1 after a reset.
    pub const fn new(ranges: &'static [&'static [u64]]) -> FlashLimits {
        FlashLimits { ranges, reset_range: 1 }
    }

    /// How many wait states FLASH_ACR LATENCY can set: those range 1
    /// lists.
    pub fn latencies(self) -> u32 {
        self.ranges[0].len() as u32
    }

    /// How many voltage ranges there are.
    pub fn ranges(self) -> usize {
        self.ranges.len()
    }

    /// The highest HCLK frequency in `range` with `latency` wait states.
    fn max_hclk(self, range: usize, latency: u32) -> u64 {
        let limits = self.ranges[range - 1];
        limits[(latency as usize).min(limits.len() - 1)]
    }
}

/// What a clock faster than the flash allows is not.
pub(crate) const TOO_FAST: &str = "an HCLK frequency above what FLASH_ACR LATENCY allows in the \
                                   voltage range, at which flash reads fail";

impl Clocks {
    /// The clocks after reset: HCLK at `hclk`, PCLK the same, no flash
    /// wait states, with the flash's `limits`, in their voltage range after a
    /// reset.
    pub fn new(hclk: impl Into<Rate>, limits: FlashLimits) -> Clocks {
        let hclk = hclk.into();
        assert!(
            hclk.nominal_hz <= limits.max_hclk(limits.reset_range, 0),
            "the reset clock needs no flash wait states"
        );
        Clocks {
            hclk,
            apb_divider: 1,
            apb2_divider: 1,
            apb3_divider: 1,
            fast_timers: false,
            flash_latency: 0,
            limits,
            range: limits.reset_range,
            rising: None,
            ruled_out: [const { None }; 4],
            on_pclk: 0,
            on_hsi: 0,
            on_sysclk: 0,
            hsi_ready_at: Some(Time::ZERO),
        }
    }

    pub fn limits(&self) -> FlashLimits {
        self.limits
    }

    /// The voltage range, from 1.
    pub fn range(&self) -> usize {
        self.range
    }

    /// Change the voltage range, if the flash keeps up with HCLK in it, and
    /// the clocks that run are not too fast for it.
    pub fn set_range(&mut self, range: usize) -> Result<(), PeripheralFault> {
        assert!((1..=self.limits.ranges()).contains(&range), "the chip has range {range}");
        if let Some(fault) = &self.ruled_out[range - 1] {
            return Err(fault.clone());
        }
        if self.hclk.nominal_hz > self.limits.max_hclk(range, self.flash_latency) {
            return Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        }
        self.range = range;
        Ok(())
    }

    /// Have the voltage rise to that of `range`, a faster one, which counts
    /// from `at` on.
    pub fn raise_range(&mut self, range: usize, at: Time) {
        assert!((1..self.range).contains(&range), "range {range} is faster");
        self.rising = Some((range, at));
    }

    /// Take the range that the voltage was rising to, if it is there at `now`.
    ///
    /// Whoever asks for the range, or changes what it limits, does this first
    /// on a chip whose range takes time to change.
    pub fn settle(&mut self, now: Time) -> Result<(), PeripheralFault> {
        if let Some((range, at)) = self.rising
            && now >= at
        {
            self.set_range(range)?;
            self.rising = None;
        }
        Ok(())
    }

    /// When the voltage is there, if it is still rising, as of the last
    /// [`Clocks::settle`].
    pub fn rises_until(&self) -> Option<Time> {
        self.rising.map(|(_, at)| at)
    }

    /// Whether the voltage is still rising, as of the last [`Clocks::settle`].
    pub fn is_rising(&self) -> bool {
        self.rising.is_some()
    }

    /// HCLK's nominal frequency.
    pub fn hclk(&self) -> u64 {
        self.hclk.nominal_hz
    }

    /// HCLK's rate.
    pub fn rate(&self) -> Rate {
        self.hclk
    }

    /// HCLK cycles per PCLK cycle, PCLK1 on a chip with two APBs.
    pub fn apb_divider(&self) -> u64 {
        self.apb_divider
    }

    /// HCLK cycles per PCLK2 cycle, on a chip with two APBs.
    pub fn apb2_divider(&self) -> u64 {
        self.apb2_divider
    }

    /// HCLK cycles per PCLK3 cycle, on a chip with three APBs.
    pub fn apb3_divider(&self) -> u64 {
        self.apb3_divider
    }

    /// HCLK cycles per cycle of the PCLK of `apb`.
    pub fn divider(&self, apb: Apb) -> u64 {
        match apb {
            Apb::One => self.apb_divider,
            Apb::Two => self.apb2_divider,
            Apb::Three => self.apb3_divider,
        }
    }

    /// HCLK cycles per cycle of the clock of the timers on `apb`.
    ///
    /// RM0490 rev 6 section 6.2.11: PCLK with the APB prescaler at 1, else
    /// twice PCLK. RM0383 rev 4 section 6.2: with TIMPRE set, HCLK with it at 1
    /// or 2, else four times PCLK.
    pub fn timer_divider(&self, apb: Apb) -> u64 {
        let multiple = if self.fast_timers { 4 } else { 2 };
        (self.divider(apb) / multiple).max(1)
    }

    pub fn flash_latency(&self) -> u32 {
        self.flash_latency
    }

    /// Change HCLK, if the flash keeps up with it, and no peripheral counts the
    /// HSI's periods in its cycles.
    pub fn set_hclk(&mut self, rate: impl Into<Rate>) -> Result<(), PeripheralFault> {
        let rate = rate.into();
        if rate.nominal_hz != self.hclk.nominal_hz && self.on_hsi > 0 {
            // The I2C of the STM32F3 works out its timing in HCLK cycles from
            // HCLK when it starts, so a change would go unnoticed.
            return Err(PeripheralFault::Unmodelled {
                what: "changing HCLK while a peripheral counts the HSI's periods in HCLK cycles",
            });
        }
        if rate.nominal_hz > self.limits.max_hclk(self.range, self.flash_latency) {
            return Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        }
        self.hclk = rate;
        Ok(())
    }

    /// Change the flash wait states, if they are enough for HCLK.
    pub fn set_flash_latency(&mut self, latency: u32) -> Result<(), PeripheralFault> {
        self.set_flash_reads(self.limits, latency)
    }

    /// Change the flash's limits, for one with several ways to read, and its
    /// wait states, if they are enough for HCLK.
    pub fn set_flash_reads(
        &mut self,
        limits: FlashLimits,
        latency: u32,
    ) -> Result<(), PeripheralFault> {
        if self.hclk.nominal_hz > limits.max_hclk(self.range, latency) {
            return Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        }
        self.limits = limits;
        self.flash_latency = latency;
        Ok(())
    }

    /// Change the APB prescaler, PCLK1's on a chip with two APBs, unless a
    /// peripheral is counting PCLK cycles.
    pub fn set_apb_divider(&mut self, divider: u64) -> Result<(), PeripheralFault> {
        self.check_pclk(divider, self.apb_divider)?;
        self.apb_divider = divider;
        Ok(())
    }

    /// Change PCLK2's prescaler, on a chip with two APBs, unless a peripheral
    /// is counting PCLK cycles.
    pub fn set_apb2_divider(&mut self, divider: u64) -> Result<(), PeripheralFault> {
        self.check_pclk(divider, self.apb2_divider)?;
        self.apb2_divider = divider;
        Ok(())
    }

    /// Change PCLK3's prescaler, on a chip with three APBs, unless a peripheral
    /// is counting PCLK cycles.
    pub fn set_apb3_divider(&mut self, divider: u64) -> Result<(), PeripheralFault> {
        self.check_pclk(divider, self.apb3_divider)?;
        self.apb3_divider = divider;
        Ok(())
    }

    /// Change whether the timers run on up to four times PCLK, RCC_DCKCFGR's
    /// TIMPRE, unless a peripheral is counting PCLK cycles.
    pub fn set_fast_timers(&mut self, fast: bool) -> Result<(), PeripheralFault> {
        if fast != self.fast_timers && self.on_pclk > 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "changing RCC_DCKCFGR TIMPRE while a peripheral counts PCLK cycles",
            });
        }
        self.fast_timers = fast;
        Ok(())
    }

    /// Refuse a prescaler's change from `old` to `new` while a peripheral
    /// counts PCLK cycles. Peripherals do not say which APB they are on, so
    /// that holds for either.
    fn check_pclk(&self, new: u64, old: u64) -> Result<(), PeripheralFault> {
        if new != old && self.on_pclk > 0 {
            // A USART, a timer or the WWDG works out its timing in HCLK cycles
            // from the divider when it starts, so a change would go unnoticed.
            return Err(PeripheralFault::Unmodelled {
                what: "changing the APB prescaler while a peripheral counts PCLK cycles",
            });
        }
        Ok(())
    }

    /// A peripheral that counts the HSI's periods in HCLK cycles starts or
    /// stops running: while any does, HCLK stays as it is, and RCC keeps the
    /// HSI on.
    pub fn hold_hsi(&mut self, running: bool) {
        if running {
            self.on_hsi += 1;
        } else {
            self.on_hsi =
                self.on_hsi.checked_sub(1).expect("a peripheral stops only after it started");
        }
    }

    /// Whether a peripheral runs on the HSI: see [`Clocks::hold_hsi`].
    pub fn hsi_held(&self) -> bool {
        self.on_hsi > 0
    }

    /// A peripheral on PCLK starts or stops running: while any does, the
    /// APB prescaler stays as it is.
    /// A peripheral that counts SYSCLK's cycles as HCLK's, which they are with
    /// the AHB prescaler at 1, starts or stops running: while any does, the
    /// prescaler stays at 1.
    pub fn hold_sysclk(&mut self, running: bool) {
        if running {
            self.on_sysclk += 1;
        } else {
            self.on_sysclk =
                self.on_sysclk.checked_sub(1).expect("a peripheral stops only after it started");
        }
    }

    /// Refuse a change of the AHB prescaler from `old` to `new` while a
    /// peripheral counts SYSCLK's cycles as HCLK's.
    pub fn check_ahb_divider(&self, old: u64, new: u64) -> Result<(), PeripheralFault> {
        if new != old && self.on_sysclk > 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "changing the AHB prescaler while a peripheral counts SYSCLK cycles",
            });
        }
        Ok(())
    }

    pub fn hold_pclk(&mut self, running: bool) {
        if running {
            self.on_pclk += 1;
        } else {
            self.on_pclk =
                self.on_pclk.checked_sub(1).expect("a peripheral stops only after it started");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RM0490 rev 6 table 14: up to 24 MHz with no wait state, up to 48 MHz
    /// with one.
    #[test]
    fn hclk_is_limited_by_the_flash_wait_states() {
        let mut clocks = Clocks::new(12_000_000, FlashLimits::C0);
        let too_fast = Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        assert_eq!(clocks.set_hclk(24_000_000), Ok(()));
        assert_eq!(clocks.set_hclk(48_000_000), too_fast);
        assert_eq!(clocks.set_flash_latency(1), Ok(()));
        assert_eq!(clocks.set_hclk(48_000_000), Ok(()));
        assert_eq!(clocks.set_flash_latency(0), too_fast);
        assert_eq!((clocks.hclk(), clocks.flash_latency()), (48_000_000, 1));
    }

    /// The APB prescaler may not change while a peripheral counts PCLK cycles.
    ///
    /// The USARTs work out their bit lengths from it, and the timers their
    /// counter clock.
    #[test]
    fn the_apb_prescaler_stays_while_a_peripheral_counts_pclk() {
        let mut clocks = Clocks::new(12_000_000, FlashLimits::C0);
        clocks.hold_pclk(true);
        let refusal = PeripheralFault::Unmodelled {
            what: "changing the APB prescaler while a peripheral counts PCLK cycles",
        };
        assert_eq!(clocks.set_apb_divider(2), Err(refusal));
        assert_eq!(clocks.set_apb_divider(1), Ok(()), "keeping it is fine");
        clocks.hold_pclk(false);
        assert_eq!(clocks.set_apb_divider(2), Ok(()));
        assert_eq!(clocks.apb_divider(), 2);
    }

    /// On the F3, PCLK1 and PCLK2 have prescalers of their own, and neither may
    /// change while a peripheral counts PCLK cycles.
    ///
    /// RM0316 rev 10 section 9.2: "Several prescalers can be used to configure
    /// the AHB frequency, the high speed APB (APB2) and the low speed APB
    /// (APB1) domains."
    #[test]
    fn the_f3_has_a_prescaler_for_each_apb() {
        let mut clocks = Clocks::new(8_000_000, FlashLimits::F3);
        assert_eq!(clocks.set_apb_divider(2), Ok(()));
        assert_eq!(clocks.set_apb2_divider(4), Ok(()));
        assert_eq!((clocks.apb_divider(), clocks.apb2_divider()), (2, 4));
        clocks.hold_pclk(true);
        let refusal = PeripheralFault::Unmodelled {
            what: "changing the APB prescaler while a peripheral counts PCLK cycles",
        };
        assert_eq!(clocks.set_apb2_divider(1), Err(refusal));
        assert_eq!(clocks.set_apb2_divider(4), Ok(()), "keeping it is fine");
    }

    /// On the U5, PCLK3 has a prescaler of its own too, which stays while a
    /// peripheral counts PCLK cycles.
    ///
    /// RM0456 rev 7 section 11.8.8.
    #[test]
    fn the_u5_has_a_prescaler_for_apb3() {
        let mut clocks = Clocks::new(4_000_000, FlashLimits::U5);
        assert_eq!(clocks.set_apb3_divider(8), Ok(()));
        let dividers = [Apb::One, Apb::Two, Apb::Three].map(|apb| clocks.divider(apb));
        assert_eq!(dividers, [1, 1, 8]);
        clocks.hold_pclk(true);
        assert!(clocks.set_apb3_divider(1).is_err());
    }

    /// RM0456 rev 7 sections 11.8.33 to 11.8.36.
    #[test]
    fn the_u5_has_peripherals_on_three_apbs() {
        let apb = |peripheral| apb_of(crate::stm32u545::device(), peripheral);
        assert_eq!((apb("USART3"), apb("LPTIM2")), (Some(Apb::One), Some(Apb::One)));
        assert_eq!((apb("USART1"), apb("LPUART1")), (Some(Apb::Two), Some(Apb::Three)));
        assert_eq!(apb("GPIOA"), None);
    }

    /// On the F4, the wait states allow less the lower the supply is.
    ///
    /// RM0383 rev 4 table 5.
    #[test]
    fn the_f4_needs_more_wait_states_at_a_lower_supply() {
        let too_fast = Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        let table: [&[u64]; 4] = [
            &[30, 64, 90, 100],
            &[24, 48, 72, 96, 100],
            &[18, 36, 54, 72, 90, 100],
            &[16, 32, 48, 64, 80, 96, 100],
        ];
        for (range, limits) in (1..).zip(table) {
            let mut clocks = Clocks::new(16_000_000, FlashLimits::F4);
            assert_eq!(clocks.set_range(range), Ok(()));
            for (latency, mhz) in (0..).zip(limits) {
                let max = mhz * 1_000_000;
                assert_eq!(clocks.set_flash_latency(latency), Ok(()), "{range} {latency}");
                assert_eq!(clocks.set_hclk(max + 1), too_fast, "{range} {latency}");
                assert_eq!(clocks.set_hclk(max), Ok(()), "{range} {latency}");
            }
        }
    }

    /// On the G0, in range 1, up to 24 MHz with no wait state, 48 MHz with
    /// one and 64 MHz with two.
    ///
    /// RM0444 rev 6 table 13.
    #[test]
    fn the_g0_in_range_1_runs_up_to_64_mhz_with_two_wait_states() {
        let mut clocks = Clocks::new(16_000_000, FlashLimits::G0);
        let too_fast = Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        for (latency, max) in [(0, 24_000_000), (1, 48_000_000), (2, 64_000_000)] {
            assert_eq!(clocks.set_flash_latency(latency), Ok(()), "{latency}");
            assert_eq!(clocks.set_hclk(max + 1), too_fast, "{latency}");
            assert_eq!(clocks.set_hclk(max), Ok(()), "{latency}");
        }
        assert_eq!(clocks.set_flash_latency(1), too_fast);
        assert_eq!(FlashLimits::G0.latencies(), 3);
    }

    /// On the G0, in range 2, up to 8 MHz with no wait state and 16 MHz with
    /// one, or more. The range may not fall while HCLK is above its limit.
    ///
    /// RM0444 rev 6 table 13, which gives range 2 no frequency for 2 wait
    /// states.
    #[test]
    fn the_g0_in_range_2_runs_up_to_16_mhz() {
        let mut clocks = Clocks::new(16_000_000, FlashLimits::G0);
        let too_fast = Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        assert_eq!(clocks.set_range(2), too_fast);
        assert_eq!(clocks.set_hclk(8_000_000), Ok(()));
        assert_eq!(clocks.set_range(2), Ok(()));
        assert_eq!(clocks.set_hclk(8_000_001), too_fast);
        for latency in [1, 2] {
            assert_eq!(clocks.set_flash_latency(latency), Ok(()), "{latency}");
            assert_eq!(clocks.set_hclk(16_000_001), too_fast, "{latency}");
            assert_eq!(clocks.set_hclk(16_000_000), Ok(()), "{latency}");
        }
        assert_eq!(clocks.range(), 2);
    }

    /// A range that the voltage rises to counts once it is there. The U5's
    /// VOSRDY tells when: RM0456 rev 7 section 10.10.4.
    #[test]
    fn a_raised_range_counts_once_the_voltage_is_there() {
        let mut clocks = Clocks::new(4_000_000, FlashLimits::U5);
        clocks.raise_range(1, Time::from_us(47));
        clocks.settle(Time::from_us(46)).unwrap();
        assert_eq!((clocks.range(), clocks.is_rising()), (4, true));
        clocks.settle(Time::from_us(47)).unwrap();
        assert_eq!((clocks.range(), clocks.is_rising()), (1, false));
    }

    /// A range that the clocks rule out is refused, and only that.
    #[test]
    fn a_range_that_a_clock_rules_out_is_refused() {
        let fault = PeripheralFault::Unmodelled { what: "a clock too fast for range 4" };
        let mut clocks = Clocks::new(4_000_000, FlashLimits::U5);
        clocks.ruled_out[3] = Some(fault.clone());
        assert_eq!(clocks.set_range(3), Ok(()));
        assert_eq!(clocks.set_range(4), Err(fault));
        assert_eq!(clocks.range(), 3);
    }

    /// On the U5, the wait states allow less in a lower voltage range, and with
    /// low-power reads. The chip starts in range 4.
    ///
    /// RM0456 rev 7 tables 54 and 55. For low-power reads in ranges 1 to 3,
    /// "WS >= HCLK (MHz) / 10 - 1", up to the last frequency of table 54.
    #[test]
    fn the_u5_needs_more_wait_states_in_a_lower_range_and_for_low_power_reads() {
        let too_fast = Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        let normal: [&[u64]; 4] =
            [&[32, 64, 96, 128, 160], &[30, 60, 90, 110], &[24, 48, 55], &[12, 25]];
        let by_ten = |last: u64| (1..=16).map(|n| (n * 10).min(last)).collect::<Vec<_>>();
        let low_power = [&by_ten(160)[..], &by_ten(110), &by_ten(55), &[8, 16, 25]];
        for (limits, table) in [(FlashLimits::U5, normal), (FlashLimits::U5_LOW_POWER, low_power)] {
            for (range, row) in (1..).zip(table) {
                let mut clocks = Clocks::new(4_000_000, FlashLimits::U5);
                assert_eq!(clocks.range(), 4, "after a reset");
                clocks.set_range(range).unwrap();
                for (latency, mhz) in (0..).zip(row) {
                    let max = mhz * 1_000_000;
                    clocks.set_flash_reads(limits, latency).unwrap();
                    assert_eq!(clocks.set_hclk(max + 1), too_fast, "{range} {latency}");
                    assert_eq!(clocks.set_hclk(max), Ok(()), "{range} {latency}");
                }
            }
        }
    }

    /// Low-power reads that are too slow for HCLK are refused, and change
    /// nothing. RM0456 rev 7 table 55: 8 MHz without wait states in range 4.
    #[test]
    fn low_power_reads_need_a_slow_enough_hclk() {
        let mut clocks = Clocks::new(4_000_000, FlashLimits::U5);
        clocks.set_hclk(12_000_000).unwrap();
        let too_fast = Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        assert_eq!(clocks.set_flash_reads(FlashLimits::U5_LOW_POWER, 0), too_fast);
        assert_eq!(clocks.limits(), FlashLimits::U5);
        assert_eq!(clocks.set_flash_reads(FlashLimits::U5_LOW_POWER, 1), Ok(()));
    }

    /// RM0383 rev 4 section 6.2: with TIMPRE clear, the timers run on HCLK with
    /// the APB prescaler at 1, else on twice PCLK. With it set, on HCLK with it
    /// at 1 or 2, else on four times PCLK.
    #[test]
    fn timpre_gives_the_timers_up_to_four_times_pclk() {
        let mut clocks = Clocks::new(16_000_000, FlashLimits::F4);
        for (divider, twice, four_times) in [(1, 1, 1), (2, 1, 1), (4, 2, 1), (8, 4, 2), (16, 8, 4)]
        {
            clocks.set_apb2_divider(divider).unwrap();
            clocks.set_fast_timers(false).unwrap();
            assert_eq!(clocks.timer_divider(Apb::Two), twice);
            clocks.set_fast_timers(true).unwrap();
            assert_eq!(clocks.timer_divider(Apb::Two), four_times);
        }
    }
}
