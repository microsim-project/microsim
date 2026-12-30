//! The three PLLs of the STM32U5, and what their registers ask for: RM0456 rev
//! 7 sections 11.4.6 and 11.8.9 to 11.8.17, and DS14216 rev 5 table 87.
//!
//! PLLxFRACEN latches the fraction in RCC_PLLxFRACR as it goes from 0 to 1. The
//! VCO runs at N plus that fraction times the input. "The fractional
//! information used by the PLL is reset when disabling the PLL".

use microsim_core::PeripheralFault;
use microsim_core::sim::Time;

use super::reg;

// RCC_PLL1CFGR to RCC_PLL3CFGR, sections 11.8.9 to 11.8.11.
pub const SRC: u32 = 0b11;
const RGE: u32 = 0b11 << 2;
pub const FRACEN: u32 = 1 << 4;
const M: u32 = 0b1111 << 8;
/// PLL1's alone.
pub const MBOOST: u32 = 0b1111 << 12;
pub const PEN: u32 = 1 << 16;
pub const QEN: u32 = 1 << 17;
pub const REN: u32 = 1 << 18;
/// The bits that may change while the PLL is on.
pub const OUTPUTS: u32 = PEN | QEN | REN;
pub const CFGR: u32 = SRC | RGE | FRACEN | M | MBOOST | OUTPUTS;

/// SRC's values.
pub const FROM_MSIS: u32 = 1;
pub const FROM_HSI16: u32 = 2;
pub const FROM_HSE: u32 = 3;

/// The bits of RCC_PLL1DIVR, section 11.8.12, and of those of the other PLLs:
/// N, P, Q and R.
pub const DIVR: u32 = 0x7F7F_FFFF;
/// N at 129, and the dividers at 2.
pub const DIVR_RESET: u32 = 0x0101_0280;

/// PLLxFRACN in RCC_PLL1FRACR, section 11.8.13, and in those of the other PLLs.
pub const FRACR: u32 = 0x1FFF << 3;
/// What PLLxFRACN counts in: 2 to the power of 13.
const FRACTIONS: u64 = 1 << 13;

/// `$before`, the name of the PLL with the index `$index`, and `$after`.
macro_rules! of_pll {
    ($index:expr, $before:literal, $after:literal) => {
        [
            concat!($before, "PLL1", $after),
            concat!($before, "PLL2", $after),
            concat!($before, "PLL3", $after),
        ][$index]
    };
}
pub(super) use of_pll;

/// The registers of a PLL, and its bits in RCC_CR and RCC_CIFR.
pub struct Registers {
    pub cfgr: u32,
    pub divr: u32,
    pub fracr: u32,
    pub on: u32,
    pub ready: u32,
    pub flag: u32,
}

/// Those of PLL1 to PLL3.
pub const PLLS: [Registers; 3] = [
    Registers {
        cfgr: reg::PLL1CFGR,
        divr: reg::PLL1DIVR,
        fracr: reg::PLL1FRACR,
        on: super::PLL1ON,
        ready: super::PLL1RDY,
        flag: super::PLL1RDYF,
    },
    Registers {
        cfgr: reg::PLL2CFGR,
        divr: reg::PLL2DIVR,
        fracr: reg::PLL2FRACR,
        on: super::PLL2ON,
        ready: super::PLL2RDY,
        flag: super::PLL2RDYF,
    },
    Registers {
        cfgr: reg::PLL3CFGR,
        divr: reg::PLL3DIVR,
        fracr: reg::PLL3FRACR,
        on: super::PLL3ON,
        ready: super::PLL3RDY,
        flag: super::PLL3RDYF,
    },
];

/// The registers of a PLL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pll {
    pub cfgr: u32,
    pub divr: u32,
    pub fracr: u32,
    /// The PLLxFRACN that the PLL uses.
    pub latched: u32,
}

impl Pll {
    pub const RESET: Pll = Pll { cfgr: 0, divr: DIVR_RESET, fracr: 0, latched: 0 };

    /// The PLL as it starts: in integer mode if PLLxFRACEN is clear.
    pub fn started(self) -> Pll {
        let latched = if self.cfgr & FRACEN == 0 { 0 } else { self.latched };
        Pll { latched, ..self }
    }

    /// The PLL with `cfgr`, which latches the fraction if it sets PLLxFRACEN.
    pub fn with_cfgr(self, cfgr: u32) -> Pll {
        let latches = cfgr & !self.cfgr & FRACEN != 0;
        Pll { cfgr, latched: if latches { self.fracr } else { self.latched }, ..self }
    }

    /// The PLL switched off, without its fraction.
    pub fn stopped(self) -> Pll {
        Pll { latched: 0, ..self }
    }

    /// The prescaler M.
    fn m(self) -> u64 {
        u64::from((self.cfgr & M) >> 8) + 1
    }

    fn n(self) -> u64 {
        u64::from(self.divr & 0x1FF) + 1
    }

    /// N and the fraction that the PLL uses, in [`FRACTIONS`].
    pub fn factor(self) -> u64 {
        self.n() * FRACTIONS + u64::from(self.latched >> 3)
    }

    /// What the outputs P, Q and R divide the VCO by.
    fn dividers(self) -> [u64; 3] {
        [9, 16, 24].map(|shift| u64::from(self.divr >> shift & 0x7F) + 1)
    }

    /// What the output R divides the VCO by.
    pub fn r_divider(self) -> u64 {
        self.dividers()[2]
    }

    /// What the output R divides the source by, before [`Pll::factor`]
    /// multiplies it.
    pub fn r(self) -> u64 {
        self.m() * self.r_divider() * FRACTIONS
    }

    /// What the output P divides the source by, as [`Pll::r`].
    pub fn p(self) -> u64 {
        self.m() * self.dividers()[0] * FRACTIONS
    }

    /// What the output Q divides the source by, as [`Pll::r`].
    pub fn q(self) -> u64 {
        self.m() * self.dividers()[1] * FRACTIONS
    }

    /// Three periods of the PLL's input from a source of `source_hz`.
    pub fn three_inputs(self, source_hz: u64) -> Time {
        Time::from_ps(3 * self.m() * 1_000_000_000_000 / source_hz)
    }

    /// What divides the PLL's source for the booster's clock, or `None` for a
    /// reserved value of MBOOST.
    pub fn booster_divider(self) -> Option<u64> {
        match (self.cfgr & MBOOST) >> 12 {
            0 => Some(1),
            n @ 1..=8 => Some(2 * u64::from(n)),
            _ => None,
        }
    }

    /// Whether the PLL with the index `index` may run from a source of
    /// nominally `source_hz` in the voltage range `range`.
    ///
    /// The output limits are the datasheet's. RM0456 rev 7 table 115 has
    /// 208 MHz in range 1, but DS14216 rev 5 table 87 has 160 MHz, and 200 MHz
    /// for the output Q of PLL1 and PLL2 "only when selected as OCTOSPI clock".
    /// The model lets the output Q run at that whatever it clocks.
    pub fn check(self, index: usize, source_hz: u64, range: usize) -> Result<(), PeripheralFault> {
        let refused = |what| Err(PeripheralFault::Unmodelled { what });
        let (most_vco, most_output) = match range {
            1 => (544, 160),
            2 => (544, 110),
            3 => (330, 55),
            _ => {
                return refused(of_pll!(index, "", " in voltage range 4 (RM0456 rev 7 table 115)"));
            }
        };
        // In units that make the input a whole number: the input times M.
        let mhz = 1_000_000 * self.m();
        if source_hz < 4 * mhz || source_hz > 16 * mhz {
            return refused(of_pll!(
                index,
                "an input of ",
                " outside 4 to 16 MHz (RM0456 rev 7 section 11.4.6)"
            ));
        }
        // 8 MHz is at the end of both ranges.
        let high = self.cfgr & RGE == RGE;
        if high && source_hz < 8 * mhz || !high && source_hz > 8 * mhz {
            return refused(of_pll!(
                index,
                "an input of ",
                " outside the range of its PLLxRGE (RM0456 rev 7 section 11.8.9)"
            ));
        }
        if self.n() < 4 {
            return refused(of_pll!(index, "a reserved N of ", " in RCC_PLLxDIVR"));
        }
        // The VCO's frequency, and a MHz of it, with the fraction.
        let (vco, mhz) = (source_hz * self.factor(), mhz * FRACTIONS);
        if vco < 128 * mhz || vco > most_vco * mhz {
            return refused(of_pll!(
                index,
                "",
                "'s VCO outside 128 to 544 MHz, or 330 MHz in range 3 (DS14216 rev 5 table 87)"
            ));
        }
        for (enable, divider) in [PEN, QEN, REN].into_iter().zip(self.dividers()) {
            let for_octospi = enable == QEN && index < 2 && range == 1;
            let most_output = if for_octospi { 200 } else { most_output };
            if self.cfgr & enable != 0 && vco > most_output * mhz * divider {
                return refused(of_pll!(
                    index,
                    "an output of ",
                    " too fast for the voltage range (DS14216 rev 5 table 87)"
                ));
            }
        }
        let r = self.dividers()[2];
        // The other PLLs divide by any number there.
        if index == 0 && self.cfgr & REN != 0 && r > 1 && !r.is_multiple_of(2) {
            return refused("a reserved value of RCC_PLL1DIVR's PLL1R");
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The PLL with the factor and dividers `n` and `[m, p, q, r]`, all its
    /// outputs on, and PLL1RGE for an input from 8 MHz if `high`.
    fn pll(n: u32, [m, p, q, r]: [u32; 4], high: bool) -> Pll {
        let cfgr = OUTPUTS | (m - 1) << 8 | if high { RGE } else { 0 };
        let divr = (r - 1) << 24 | (q - 1) << 16 | (p - 1) << 9 | (n - 1);
        Pll { cfgr, divr, ..Pll::RESET }
    }

    fn allowed(pll: Pll, source_mhz: u64, range: usize) -> bool {
        pll.check(0, source_mhz * 1_000_000, range).is_ok()
    }

    /// RM0456 rev 7 sections 11.4.6 and 11.8.9: the input is 4 to 16 MHz, and
    /// PLL1RGE is 0b11 for 8 to 16 MHz.
    #[test]
    fn the_input_is_4_to_16_mhz_in_the_range_of_pll1rge() {
        for (source, m, high, ok) in [
            (4, 1, false, true),
            (3, 1, false, false),
            (8, 1, false, true),
            (8, 1, true, true),
            (9, 1, false, false),
            (7, 1, true, false),
            (16, 1, true, true),
            (17, 1, true, false),
            (48, 3, true, true),
            (48, 2, true, false),
            (48, 12, false, true),
            (48, 13, false, false),
        ] {
            let n = 200 * m / source as u32;
            assert_eq!(allowed(pll(n, [m, 4, 4, 4], high), source, 1), ok, "{source} / {m}");
        }
    }

    /// DS14216 rev 5 table 87: the VCO runs at 128 to 544 MHz, and to 330 MHz
    /// in range 3. RM0456 rev 7 table 115: range 4 has no PLL.
    #[test]
    fn the_vco_has_its_limits() {
        for (n, range, ok) in [
            (32, 1, true),
            (31, 1, false),
            (136, 1, true),
            (137, 1, false),
            (136, 2, true),
            (137, 2, false),
            (82, 3, true),
            (83, 3, false),
            (40, 4, false),
        ] {
            assert_eq!(allowed(pll(n, [1, 10, 10, 10], false), 4, range), ok, "{n} {range}");
        }
    }

    /// DS14216 rev 5 table 87: P, Q and R run at up to 160, 110 and 55 MHz in
    /// ranges 1 to 3, while they are on.
    #[test]
    fn an_output_has_its_limit_while_it_is_on() {
        for (n, range, ok) in
            [(40, 1, true), (41, 1, false), (27, 2, true), (28, 2, false), (13, 3, true)]
        {
            for (output, enable) in [PEN, QEN, REN].into_iter().enumerate() {
                let mut dividers = [1, 8, 8, 8];
                dividers[output + 1] = 2;
                let pll = pll(2 * n, dividers, false);
                let ok = ok || range == 1 && enable == QEN;
                // The VCO in ranges 1 and 2, and with an N of 26, is too slow.
                let too_slow = 8 * n < 128;
                assert_eq!(allowed(pll, 4, range), ok && !too_slow, "{n} {range} {output}");
                let off = Pll { cfgr: pll.cfgr & !enable, ..pll };
                assert_eq!(allowed(off, 4, range), !too_slow, "{n} {range} {output}");
            }
        }
        assert!(allowed(pll(55, [1, 4, 4, 4], false), 4, 3));
        assert!(!allowed(pll(56, [1, 4, 4, 4], false), 4, 3));
    }

    /// DS14216 rev 5 table 87's note 2: "PLL1 output Q and PLL2 output Q can be
    /// up to 200 MHz only when selected as OCTOSPI clock."
    #[test]
    fn the_output_q_of_pll1_and_pll2_runs_at_up_to_200_mhz_in_range_1() {
        for (n, index, ok) in
            [(100, 0, true), (102, 0, false), (100, 1, true), (82, 2, false), (80, 2, true)]
        {
            let mut pll = pll(n, [1, 8, 2, 8], false);
            pll.cfgr &= !(PEN | REN);
            assert_eq!(pll.check(index, 4_000_000, 1).is_ok(), ok, "{n} {index}");
        }
    }

    /// RM0456 rev 7 section 11.8.12: N is 4 to 512, and R divides by 1 or an
    /// even number.
    #[test]
    fn reserved_factors_are_refused() {
        assert!(allowed(pll(8, [1, 4, 4, 4], true), 16, 1));
        assert!(!allowed(pll(3, [1, 4, 4, 4], true), 16, 1));
        assert!(allowed(pll(10, [1, 3, 3, 1], true), 16, 1));
        let odd = pll(10, [1, 3, 3, 3], true);
        assert!(!allowed(odd, 16, 1));
        // Sections 11.8.14 and 11.8.16 have PLL2 and PLL3 divide by 3 too.
        assert_eq!([1, 2].map(|index| odd.check(index, 16_000_000, 1)), [Ok(()), Ok(())]);
    }

    /// RM0456 rev 7 section 11.4.6: the VCO runs at the input times N plus
    /// PLLxFRACN / 8192, so the limits of DS14216 rev 5 table 87 count with it.
    #[test]
    fn the_fraction_counts_for_the_limits() {
        let with = |n, [p, fraction]: [u32; 2]| Pll {
            latched: fraction << 3,
            ..pll(n, [1, p, 4, 4], false)
        };
        assert_eq!(with(40, [4, 8191]).factor(), 40 * 8192 + 8191);
        assert!(allowed(with(136, [4, 0]), 4, 1));
        assert!(!allowed(with(136, [4, 1]), 4, 1));
        assert!(allowed(with(80, [2, 0]), 4, 1));
        assert!(!allowed(with(80, [2, 1]), 4, 1));
    }

    /// RM0456 rev 7 section 11.8.9: PLL1MBOOST.
    #[test]
    fn mboost_divides_by_1_or_an_even_number_up_to_16() {
        let divider = |mboost: u32| Pll { cfgr: mboost << 12, ..Pll::RESET }.booster_divider();
        let dividers: Vec<_> = (0..16).map_while(divider).collect();
        assert_eq!(dividers, [1, 2, 4, 6, 8, 10, 12, 14, 16]);
        assert_eq!(divider(15), None);
    }
}
