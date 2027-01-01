//! The clock tree, which the peripherals share. TRM 1.4 section 6.2.
//!
//! [`crate::system`] selects the CPU's clock and with it APB_CLK,
//! [`crate::rtc_cntl`] has the clocks of the RTC and powers the PLL, and
//! [`crate::ana_i2c`] sets the PLL up.
//!
//! The crystal has 40 MHz, as the chip supports no other (datasheet v2.5
//! section 4.1.3.1). The RC oscillators have their typical frequencies, 17.5
//! MHz and 136 kHz (section 6.2.3), whatever trims them. An edge of each clock
//! is at the start of the simulation.
// TODO: measure on hardware the frequencies of the RC oscillators, and what
// SCK_DCAP and FOSC_DFREQ do to them.
//!
//! The PLL runs as soon as it is powered and set up. ESP-IDF and esp-hal switch
//! to it without a wait.
// TODO: measure on hardware how long the PLL takes to lock.

use microsim_core::chip::DomainId;
use microsim_core::sim::{Rate, Time};

use crate::system::{CACHE_CONTROL_RESET, ICACHE_CLK_ON, ICACHE_RESET, RESETS};

/// XTAL_CLK.
pub(crate) const XTAL_HZ: u64 = 40_000_000;
/// RC_FAST_CLK.
const RC_FAST_HZ: u64 = 17_500_000;
/// RC_SLOW_CLK.
const RC_SLOW_HZ: u64 = 136_000;

const PS_PER_SECOND: u128 = 1_000_000_000_000;

/// A clock that runs: an oscillator behind a divider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Beat {
    hz: u64,
    divider: u64,
}

impl Beat {
    pub const XTAL: Beat = Beat { hz: XTAL_HZ, divider: 1 };
    pub const RC_FAST: Beat = Beat { hz: RC_FAST_HZ, divider: 1 };
    pub const RC_SLOW: Beat = Beat { hz: RC_SLOW_HZ, divider: 1 };

    /// The clock of `hz`.
    pub const fn of(hz: u64) -> Beat {
        Beat { hz, divider: 1 }
    }

    /// The clock divided by `divider`.
    pub const fn divided(self, divider: u64) -> Beat {
        Beat { hz: self.hz, divider: self.divider * divider }
    }

    /// Its rate, to the hertz.
    pub fn rate(self) -> Rate {
        self.hz().into()
    }

    /// Its frequency, to the hertz.
    pub fn hz(self) -> u64 {
        (self.hz + self.divider / 2) / self.divider
    }

    /// The number of its edges up to `time`, after the one at the start.
    pub fn edges(self, time: Time) -> u64 {
        let edges = u128::from(time.as_ps()) * u128::from(self.hz)
            / (PS_PER_SECOND * u128::from(self.divider));
        edges as u64
    }

    /// The time of the edge that is the last of `edges`, or the end of time.
    pub fn time_of(self, edges: u64) -> Time {
        let ps = u128::from(edges) * u128::from(self.divider) * PS_PER_SECOND;
        let ps = ps.div_ceil(u128::from(self.hz));
        u64::try_from(ps).map_or(Time::MAX, Time::from_ps)
    }
}

/// The edges of a clock that may change, counted.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Counted {
    beat: Beat,
    /// The count at the edge `from` of `beat`.
    base: u64,
    from: u64,
}

impl Counted {
    /// A count that is 0 at `now`.
    pub fn new(beat: Beat, now: Time) -> Counted {
        Counted { beat, base: 0, from: beat.edges(now) }
    }

    pub fn beat(&self) -> Beat {
        self.beat
    }

    /// The count at `now`, which is not before the last change.
    pub fn count(&self, now: Time) -> u64 {
        self.base + (self.beat.edges(now) - self.from)
    }

    /// When the count gets to `count`, as long as the clock does not change.
    pub fn time_of(&self, count: u64) -> Time {
        self.beat.time_of(self.from.saturating_add(count.saturating_sub(self.base)))
    }

    /// Count the edges of `beat` from `now` on.
    pub fn switch(&mut self, beat: Beat, now: Time) {
        *self = Counted { beat, base: self.count(now), from: beat.edges(now) };
    }
}

/// What CPU_CLK comes from (table 6.2-1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Source {
    Xtal,
    Pll,
    RcFast,
}

/// The clocks, as the peripherals see them.
#[derive(Clone)]
pub(crate) struct Clocks {
    /// What CPU_CLK comes from. [`crate::system`] sets it, and APB_CLK.
    pub source: Source,
    pub apb: Counted,
    /// SYSTEM_PERIP_CLK_EN0_REG and SYSTEM_PERIP_CLK_EN1_REG.
    pub enables: [u32; 2],
    /// SYSTEM_PERIP_RST_EN0_REG and SYSTEM_PERIP_RST_EN1_REG.
    pub resets: [u32; 2],
    /// SYSTEM_CACHE_CONTROL_REG.
    pub cache: u32,
    /// The clock that the controllers of the flash run from, once it is added.
    pub flash: Option<DomainId>,
    /// RC_FAST_CLK, if it is on. [`crate::rtc_cntl`] sets it, and the next
    /// three.
    pub rc_fast: Option<Beat>,
    /// RC_FAST_DIV_CLK, if it is on.
    pub rc_fast_div: Option<Beat>,
    /// RTC_SLOW_CLK.
    pub rtc_slow: Beat,
    /// The PLL is powered.
    pub pll_is_on: bool,
    /// The frequency the PLL is set up for. [`crate::ana_i2c`] sets it.
    pub pll_hz: Option<u64>,
}

impl Clocks {
    /// The clocks as SYSTEM has them after a reset (section 6.2.4.1), with
    /// those of RTC_CNTL to come.
    pub fn new(enables: [u32; 2]) -> Clocks {
        Clocks {
            source: Source::Xtal,
            apb: Counted { beat: Beat::XTAL.divided(2), base: 0, from: 0 },
            enables,
            resets: RESETS,
            cache: CACHE_CONTROL_RESET,
            flash: None,
            rc_fast: None,
            rc_fast_div: None,
            rtc_slow: Beat::RC_SLOW,
            pll_is_on: false,
            pll_hz: None,
        }
    }

    /// Whether the cache has its clock and is not held in reset.
    pub fn cache_runs(&self) -> bool {
        self.cache & (ICACHE_CLK_ON | ICACHE_RESET) == ICACHE_CLK_ON
    }

    /// The frequency of the PLL, if it runs.
    pub fn pll(&self) -> Option<u64> {
        self.pll_hz.filter(|_| self.pll_is_on)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_count_goes_on_when_its_clock_changes() {
        let mut count = Counted::new(Beat::of(1_000_000), Time::from_us(10));
        assert_eq!(count.count(Time::from_us(25)), 15);
        assert_eq!(count.time_of(20), Time::from_us(30));
        count.switch(Beat::of(1_000_000).divided(4), Time::from_us(26));
        assert_eq!(count.count(Time::from_us(26)), 16);
        // Its edges are at whole multiples of 4 µs.
        assert_eq!(count.count(Time::from_us(28)), 17);
        assert_eq!(count.time_of(18), Time::from_us(32));
    }

    #[test]
    fn an_edge_is_counted_at_its_time_and_not_before() {
        let beat = Beat::RC_FAST.divided(256);
        for edge in [1, 2, 3, 1000, 68_359, 1 << 40] {
            let time = beat.time_of(edge);
            assert_eq!(beat.edges(time), edge);
            assert_eq!(beat.edges(Time::from_ps(time.as_ps() - 1)), edge - 1);
        }
    }
}
