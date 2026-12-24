//! PLL1 of the STM32U5, in integer mode, and what its registers ask for: RM0456
//! rev 7 sections 11.4.6, 11.8.9 and 11.8.12, and DS14216 rev 5 table 87.

use microsim_core::PeripheralFault;

// RCC_PLL1CFGR, section 11.8.9.
pub const SRC: u32 = 0b11;
const RGE: u32 = 0b11 << 2;
pub const FRACEN: u32 = 1 << 4;
const M: u32 = 0b1111 << 8;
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

/// The bits of RCC_PLL1DIVR, section 11.8.12: N, P, Q and R.
pub const DIVR: u32 = 0x7F7F_FFFF;
/// N at 129, and the dividers at 2.
pub const DIVR_RESET: u32 = 0x0101_0280;

/// RCC_PLL1CFGR and RCC_PLL1DIVR.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pll {
    pub cfgr: u32,
    pub divr: u32,
}

impl Pll {
    pub const RESET: Pll = Pll { cfgr: 0, divr: DIVR_RESET };

    /// The prescaler M.
    fn m(self) -> u64 {
        u64::from((self.cfgr & M) >> 8) + 1
    }

    /// The factor N of the VCO.
    pub fn n(self) -> u64 {
        u64::from(self.divr & 0x1FF) + 1
    }

    /// What the outputs P, Q and R divide the VCO by.
    fn dividers(self) -> [u64; 3] {
        [9, 16, 24].map(|shift| u64::from(self.divr >> shift & 0x7F) + 1)
    }

    /// What the output R divides the source by, before N multiplies it.
    pub fn r(self) -> u64 {
        self.m() * self.dividers()[2]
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

    /// Whether the PLL may run from a source of nominally `source_hz` in the
    /// voltage range `range`.
    ///
    /// The output limits are the datasheet's. RM0456 rev 7 table 115 has
    /// 208 MHz in range 1, but DS14216 rev 5 table 87 has 160 MHz, and 200 MHz
    /// for the output Q as the clock of the OCTOSPI, which has no model.
    pub fn check(self, source_hz: u64, range: usize) -> Result<(), PeripheralFault> {
        let refused = |what| Err(PeripheralFault::Unmodelled { what });
        let (most_vco, most_output) = match range {
            1 => (544, 160),
            2 => (544, 110),
            3 => (330, 55),
            _ => return refused("PLL1 in voltage range 4 (RM0456 rev 7 table 115)"),
        };
        // In units that make the input a whole number: the input times M.
        let (m, mhz) = (self.m(), 1_000_000 * self.m());
        if source_hz < 4 * mhz || source_hz > 16 * mhz {
            return refused("an input of PLL1 outside 4 to 16 MHz (RM0456 rev 7 section 11.4.6)");
        }
        // 8 MHz is at the end of both ranges.
        let high = self.cfgr & RGE == RGE;
        if high && source_hz < 8 * mhz || !high && source_hz > 8 * mhz {
            return refused(
                "an input of PLL1 outside the range of PLL1RGE (RM0456 rev 7 section 11.8.9)",
            );
        }
        if self.n() < 4 {
            return refused("a reserved value of RCC_PLL1DIVR's PLL1N");
        }
        let vco = source_hz * self.n();
        if vco < 128 * mhz || vco > most_vco * mhz {
            return refused(
                "PLL1's VCO outside 128 to 544 MHz, or 330 MHz in range 3 (DS14216 rev 5 table 87)",
            );
        }
        for (enable, divider) in [PEN, QEN, REN].into_iter().zip(self.dividers()) {
            if self.cfgr & enable != 0 && vco > most_output * 1_000_000 * m * divider {
                return refused(
                    "an output of PLL1 too fast for the voltage range (DS14216 rev 5 table 87)",
                );
            }
        }
        let r = self.dividers()[2];
        if self.cfgr & REN != 0 && r > 1 && !r.is_multiple_of(2) {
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
        Pll { cfgr, divr: (r - 1) << 24 | (q - 1) << 16 | (p - 1) << 9 | (n - 1) }
    }

    fn allowed(pll: Pll, source_mhz: u64, range: usize) -> bool {
        pll.check(source_mhz * 1_000_000, range).is_ok()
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

    /// RM0456 rev 7 section 11.8.12: N is 4 to 512, and R divides by 1 or an
    /// even number.
    #[test]
    fn reserved_factors_are_refused() {
        assert!(allowed(pll(8, [1, 4, 4, 4], true), 16, 1));
        assert!(!allowed(pll(3, [1, 4, 4, 4], true), 16, 1));
        assert!(allowed(pll(10, [1, 3, 3, 1], true), 16, 1));
        assert!(!allowed(pll(10, [1, 3, 3, 3], true), 16, 1));
    }

    /// RM0456 rev 7 section 11.8.9: PLL1MBOOST.
    #[test]
    fn mboost_divides_by_1_or_an_even_number_up_to_16() {
        let divider = |mboost: u32| Pll { cfgr: mboost << 12, divr: 0 }.booster_divider();
        let dividers: Vec<_> = (0..16).map_while(divider).collect();
        assert_eq!(dividers, [1, 2, 4, 6, 8, 10, 12, 14, 16]);
        assert_eq!(divider(15), None);
    }
}
